/* BEGIN_ICS_COPYRIGHT7 ****************************************

Copyright (c) 2015-2020, Intel Corporation
Copyright (c) 2021-2026, Cornelis Networks

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

    * Redistributions of source code must retain the above copyright notice,
      this list of conditions and the following disclaimer.
    * Redistributions in binary form must reproduce the above copyright
      notice, this list of conditions and the following disclaimer in the
      documentation and/or other materials provided with the distribution.
    * Neither the name of Cornelis Networks nor the names of its contributors
      may be used to endorse or promote products derived from this software
      without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

** END_ICS_COPYRIGHT7   ****************************************/

/* [ICS VERSION STRING: unknown] */

#include "sm_l.h"
#include "pm_l.h"
#include <iba/ibt.h>
#include "pm_topology.h"
#include "sm_dbsync.h"
#include <limits.h>
#include "if3.h"

// Dispatcher Design.
// The dispatcher has 4 primary entry points:
// PmSweepAllPortCounters - used by PMEngine to start a sweep
// DispatchNodeCallback - callback when a Node level single packet response or timeout
// DispatchPacketCallback - callback when a Node level multi-packet response or timeout
//
// Each entry point is responsible for progressing the PM sweep.
// They do this by ensuring the configured number of parallel nodes and ports
// per node are in progress.  As such a single call could issue one or
// more packets.  Each call must hence be diligent in trying to find work to
// be done, especially if a given port or node is now done.
//
// Each call returns:
// 	VSTATUS_OK - as much work as possible is in progress
// 				- typically indicates new work was started.  Could also
// 					indicate that while a port finished on a node, and there
// 					are no other ports to start, there are other ports not yet
// 					done so we can't start anything else
// 	VSTATUS_NOT_FOUND - did not start any new work
// 	other - assorted errors from low level routines, did not start any new work
//
// One complicating factor is when send's fail immediately.  This is atypical
// but could be caused by problems in the IB stack or perhaps if the local
// port is down.  In this case, the call will continue to try and find other
// work.  Send failures could be transient or perhaps due to a simple problem
// like a duplicate TID.
//
// Each entry point starts from a different perspective (fabric, node or port)
// and tries to find work.  It does this by checking state for the node/port
// it is focused on, and if there is no more work to be done for that node/port
// it must advance to a different node/port.  Once the last port on a device is
// completed, it must advance to a different node, until there are no nodes left
// or until all the possible work is started.
//
// The walking to new Nodes is done only in these three routines.  As such
// when the processing of a given Node or Port is completed, these callers
// will try to start work on the next node available (and may conclude there is
// no new work to be started)
//
// A special case is the rare case of a Send call failing.
// The present approach is for the callback to immediately try to find other
// work (B below).
// An alternative approach is to ignore the Send failure and let the
// cs_context aging and timeout mechanisms handle it (A below)
// This is a trade-off between:
// A. Increasing the PM sweep time when some or all sends fail
// B. spending more time in a callback to search/try more work

static Status_t DispatchNextPacket(Pm_t *pm, PmDispatcherNode_t *dispnode, PmDispatcherPacket_t *disppacket);

static uint8 DispatcherStartSweepAllPorts(Pm_t *pm, PmDispatcherNode_t *dispnode);

static Status_t DispatchNextNode(Pm_t *pm, PmDispatcherNode_t *dispnode);

static Status_t DispatchNodeNextStep(Pm_t *pm, PmNode_t *pmnodep, PmDispatcherNode_t *dispnode);
static Status_t DispatchPacketNextStep(Pm_t *pm, PmDispatcherNode_t *dispnode, PmDispatcherPacket_t *disppacket);
static __inline Status_t PmDispatcherSend(Pm_t *pm, cntxt_entry_t *entry);

static void DispatchPacketCallback(cntxt_entry_t *entry, Status_t status, void *data, Mai_t *mad);
static void DispatchNodeCallback(cntxt_entry_t *entry, Status_t status, void *data, Mai_t *mad);

static void PmVPortCountersCallback(cntxt_entry_t *entry, Status_t status, void *data, Mai_t *mad);

static void DispatchPacketDone(Pm_t *pm, PmDispatcherPacket_t *disppacket);
static void DispatchNodeDone(Pm_t *pm, PmDispatcherNode_t *dispnode); 

int MergePortIntoPacket(Pm_t *pm, PmDispatcherNode_t *dispnode, PmPort_t *pmportp, PmDispatcherPacket_t *disppacket);

size_t CalculatePortInPacket(PmDispatcherNode_t *dispnode, PmDispatcherPacket_t *disppacket);

#define CHECK_NEED_CLEAR(dispnode, portNum) \
	((dispnode)->info.needClear[(portNum)/64] & ((uint64)1 << ((portNum) % 64)))

#define SET_NEED_CLEAR(dispnode, portNum) \
	(dispnode)->info.needClear[(portNum)/64] |= ((uint64)1 << ((portNum) % 64))

// -------------------------------------------------------------------------
// Utility routines
// -------------------------------------------------------------------------

static void PmFailNodeQuery(cntxt_entry_t *entry, PmDispatcherNode_t *dispnode, uint8 method, uint16 aid)
{
	dispnode->info.u.s.failed = 1;
	PmFailNode(dispnode->pm, dispnode->info.pmnodep, PM_QUERY_STATUS_FAIL_QUERY, method, aid);
	if (entry)
		cs_cntxt_retire_nolock( entry, &dispnode->pm->Dispatcher.cntx  );
	DispatchNodeDone(dispnode->pm, dispnode);
}

static void PmFailPacketClear(cntxt_entry_t *entry, PmDispatcherPacket_t *disppacket, uint8 method, uint16 aid)
{
	PmDispatcherNode_t *dispnode = disppacket->dispnode;

	dispnode->info.u.s.failed = 1;
	PmFailPacket(dispnode->pm, disppacket, PM_QUERY_STATUS_FAIL_CLEAR, method, aid);
	if (entry)
		cs_cntxt_retire_nolock( entry, &dispnode->pm->Dispatcher.cntx  );
	DispatchPacketDone(dispnode->pm, disppacket);
}

static void PmFailPacketQuery(cntxt_entry_t *entry, PmDispatcherPacket_t *disppacket, uint8 method, uint16 aid)
{
	PmDispatcherNode_t *dispnode = disppacket->dispnode;

	dispnode->info.u.s.failed = 1;
	PmFailPacket(dispnode->pm, disppacket, PM_QUERY_STATUS_FAIL_QUERY, method, aid);
	if (entry)
		cs_cntxt_retire_nolock( entry, &dispnode->pm->Dispatcher.cntx  );
	DispatchPacketDone(dispnode->pm, disppacket);
}

// Destination LID for a packet: a switch has a single LID, while for a CA the
// packet holds exactly one port when the CA is multi-port.  Fall back to the
// node's dispatch LID if the packet has no port to take a LID from.
static __inline STL_LID PmPacketDlid(PmDispatcherPacket_t *disppacket)
{
	PmDispatcherNode_t *dispnode = disppacket->dispnode;
	PmNode_t *pmnodep = dispnode->info.pmnodep;

	if (pmnodep->nodeType == STL_NODE_SW)
		return pmnodep->Image[dispnode->pm->SweepIndex].lid;
	if (! disppacket->DispPorts[0].pmportp) {
		IB_LOG_WARN_FMT(__func__, "Packet has no port, using dispatch LID 0x%x for %.*s Guid "FMT_U64,
			dispnode->info.dispatchLid,
			(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString,
			pmnodep->NodeGUID);
		return dispnode->info.dispatchLid;
	}
	return pm_port_lid(disppacket->DispPorts[0].pmportp, dispnode->pm->SweepIndex);
}

static void PmNodeMadFail(Mai_t *mad, PmNode_t *pmnodep, STL_LID lid)
{
	IB_LOG_WARN_FMT(__func__, "PMA response for %s(%s) with bad status: 0x%x From %.*s Guid "FMT_U64" LID 0x%x",
		StlPmMadMethodToText(mad->base.method), StlPmMadAttributeToText(mad->base.aid), mad->base.status,
		(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString,
		pmnodep->NodeGUID, lid);
}

static void PmMadFailNodeQuery(cntxt_entry_t *entry, Mai_t *mad, PmDispatcherNode_t *dispnode)
{
	PmNodeMadFail(mad, dispnode->info.pmnodep, dispnode->info.dispatchLid);
	PmFailNodeQuery(entry, dispnode, mad->base.method, mad->base.aid);
}

static void PmPacketMadFail(Mai_t *mad, PmDispatcherPacket_t *disppacket)
{
#ifndef VIEO_TRACE_DISABLED
	PmNode_t *pmnodep = disppacket->dispnode->info.pmnodep;

	IB_LOG_WARN_FMT(__func__, "PMA response for %s(%s) with bad status: 0x%x From %.*s Guid "FMT_U64" LID 0x%x Ports %u",
		StlPmMadMethodToText(mad->base.method), StlPmMadAttributeToText(mad->base.aid), mad->base.status,
		(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString,
		pmnodep->NodeGUID, PmPacketDlid(disppacket), (mad->base.amod >> 24) & 0xFF);
#endif
}

static void PmMadFailPacketQuery(cntxt_entry_t *entry, Mai_t *mad, PmDispatcherPacket_t *disppacket)
{
	PmPacketMadFail(mad, disppacket);
	PmFailPacketQuery(entry, disppacket, mad->base.method, mad->base.aid);
}

static void PmNodeMadAttrWrong(Mai_t *mad, PmNode_t *pmnodep, STL_LID lid)
{
	IB_LOG_WARN_FMT(__func__, "PMA response for %s(%s) with wrong Attr: 0x%x From %.*s Guid "FMT_U64" LID 0x%x",
		StlPmMadMethodToText(mad->base.method), StlPmMadAttributeToText(mad->base.aid), mad->base.aid,
		(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString,
		pmnodep->NodeGUID, lid);
}

static void PmMadAttrWrongNodeQuery(cntxt_entry_t *entry, Mai_t *mad, PmDispatcherNode_t *dispnode)
{
	PmNodeMadAttrWrong(mad, dispnode->info.pmnodep, dispnode->info.dispatchLid);
	PmFailNodeQuery(entry, dispnode, mad->base.method, mad->base.aid);
}

static void PmNodeMadSelectWrong(Mai_t *mad, PmNode_t *pmnodep, STL_LID lid)
{
	IB_LOG_WARN_FMT(__func__, "PMA response for %s(%s) with wrong Port/VL Select From %.*s Guid "FMT_U64" LID 0x%x",
		StlPmMadMethodToText(mad->base.method), StlPmMadAttributeToText(mad->base.aid),
		(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString,
		pmnodep->NodeGUID, lid);
}

static void PmMadAttrWrongPacketQuery(cntxt_entry_t *entry, Mai_t *mad, PmDispatcherPacket_t *disppacket)
{
	PmNode_t *pmnodep = disppacket->dispnode->info.pmnodep;

	PmNodeMadAttrWrong(mad, pmnodep, PmPacketDlid(disppacket));
	PmFailPacketQuery(entry, disppacket, mad->base.method, mad->base.aid);
}

static void PmMadSelectWrongPacketQuery(cntxt_entry_t *entry, Mai_t *mad, PmDispatcherPacket_t *disppacket)
{
	PmNode_t *pmnodep = disppacket->dispnode->info.pmnodep;

	PmNodeMadSelectWrong(mad, pmnodep, PmPacketDlid(disppacket));
	PmFailPacketQuery(entry, disppacket, mad->base.method, mad->base.aid);
}

// Dispatcher Perf globals
static PmDispPerfMap_t g_pm_disp_perf_map[] = {
	{ STL_PM_ATTRIB_ID_CLASS_PORTINFO,      STL_NODE_FI, MMTHD_GET, offsetof(PmDispatcherPerf_t, hfi_get_cpi) },
	{ STL_PM_ATTRIB_ID_CLASS_PORTINFO,      STL_NODE_SW, MMTHD_GET, offsetof(PmDispatcherPerf_t, sw_get_cpi) },
	{ STL_PM_ATTRIB_ID_PORT_STATUS,         STL_NODE_FI, MMTHD_GET, offsetof(PmDispatcherPerf_t, hfi_get_cntrs) },
	{ STL_PM_ATTRIB_ID_DATA_PORT_COUNTERS,  STL_NODE_SW, MMTHD_GET, offsetof(PmDispatcherPerf_t, sw_get_data_cntrs) },
	{ STL_PM_ATTRIB_ID_ERROR_PORT_COUNTERS, STL_NODE_SW, MMTHD_GET, offsetof(PmDispatcherPerf_t, sw_get_error_cntrs) },
	{ STL_PM_ATTRIB_ID_ALL_COUNTERS,        STL_NODE_FI, MMTHD_GET, offsetof(PmDispatcherPerf_t, hfi2_get_cntrs) },
	{ STL_PM_ATTRIB_ID_FREQUENT_COUNTERS,   STL_NODE_SW, MMTHD_GET, offsetof(PmDispatcherPerf_t, sw2_get_freq_cntrs) },
	{ STL_PM_ATTRIB_ID_INFREQUENT_COUNTERS, STL_NODE_SW, MMTHD_GET, offsetof(PmDispatcherPerf_t, sw2_get_infreq_cntrs) },
	{ STL_PM_ATTRIB_ID_CLEAR_PORT_STATUS,   STL_NODE_FI, MMTHD_SET, offsetof(PmDispatcherPerf_t, hfi_clr_cntrs) },
	{ STL_PM_ATTRIB_ID_CLEAR_PORT_STATUS,   STL_NODE_SW, MMTHD_SET, offsetof(PmDispatcherPerf_t, sw_clr_cntrs) },
	{ STL_PM_ATTRIB_ID_ERROR_INFO,          STL_NODE_FI, MMTHD_GET, offsetof(PmDispatcherPerf_t, hfi_get_error_info) },
	{ STL_PM_ATTRIB_ID_ERROR_INFO,          STL_NODE_SW, MMTHD_GET, offsetof(PmDispatcherPerf_t, sw_get_error_info) },
	{ STL_PM_ATTRIB_ID_ERROR_INFO,          STL_NODE_FI, MMTHD_SET, offsetof(PmDispatcherPerf_t, hfi_set_error_info) },
	{ STL_PM_ATTRIB_ID_ERROR_INFO,          STL_NODE_SW, MMTHD_SET, offsetof(PmDispatcherPerf_t, sw_set_error_info) },
	{ 0 }
};

// Dispatcher Perf Functions
void PmDispatcherPerfInit(PmDispatcherPerf_t *perf)
{
	memset(perf, 0, sizeof(PmDispatcherPerf_t));
	g_pmDebugPerf = pm_config.pm_debug_perf;
}
static PmDispatcherPerfPhase_t *PmDispatcherPerfGetPhase(Pm_t *pm, uint16_t aid, uint8_t node_type, uint8_t method)
{
	int i;
	for (i = 0; g_pm_disp_perf_map[i].phase_aid; i++) {
		if (g_pm_disp_perf_map[i].phase_aid == aid
			&& g_pm_disp_perf_map[i].phase_node_type == node_type
			&& g_pm_disp_perf_map[i].phase_method == method)
		{
			return (PmDispatcherPerfPhase_t *)(((size_t)&pm->Dispatcher.perf_stats) + g_pm_disp_perf_map[i].phase_offset);
		}
	}
	return NULL;
}

void PmDispatcherPerfCalcStart(Pm_t *pm, Mai_t *mad, PmNode_t *pmnodep)
{
	PmDispatcherPerfPhase_t *phase = PmDispatcherPerfGetPhase(pm, mad->base.aid, pmnodep->nodeType, mad->base.method);
	if (phase && phase->phase_start == 0) {
		(void)vs_time_get(&phase->phase_start);
		phase->min_roundtrip_time = (uint64_t )-1;
	}
}
void PmDispatcherPerfCalcPost(Pm_t *pm, Mai_t *mad, cntxt_entry_t *entry, PmNode_t *pmnodep)
{
	PmDispatcherPerfPhase_t *phase = PmDispatcherPerfGetPhase(pm, mad->base.aid, pmnodep->nodeType, entry->mad.base.method);
	uint64_t roundtrip = mad->intime - entry->tstamp;
	if (phase == NULL) return;

	/* Update end phase time (last packet received) */
	phase->phase_end = mad->intime;
	phase->phase_count++;
	if (roundtrip < phase->min_roundtrip_time) {
		phase->min_roundtrip_time = roundtrip;
	}
	if (roundtrip > phase->max_roundtrip_time) {
		phase->max_roundtrip_time = roundtrip;
	}
	phase->sum_roundtrip_time += roundtrip;
}
static void PmDispatcherPerfEndHelper(PmDispatcherPerfPhase_t *phase, const char *phase_str)
{
	uint64_t avg_roundtrip_time = 0;

	if (phase->phase_count > 0) {
		avg_roundtrip_time = phase->sum_roundtrip_time / phase->phase_count;
	}
	IB_LOG_INFINI_INFO_FMT("PmDispatcherPerf", "%s, %"PRIu64", %"PRIu64", %"PRIu64", %"PRIu64", %"PRIu64,
		phase_str, phase->phase_count, (phase->phase_end - phase->phase_start),
		avg_roundtrip_time, phase->min_roundtrip_time, phase->max_roundtrip_time);
	avg_roundtrip_time = 0;
}
void PmDispatcherPerfEnd(Pm_t *pm)
{
	int i;
	char phase_desc[64];
	PmDispatcherPerfPhase_t *phase;
	IB_LOG_INFINI_INFO_FMT("PmDispatcherPerf", "Phase, NodeType, Pkt Count, Phase Time, RoundTrip (avg), RT (min), RT (max)");

	for (i = 0; g_pm_disp_perf_map[i].phase_aid; i++) {
		phase = PmDispatcherPerfGetPhase(pm, g_pm_disp_perf_map[i].phase_aid,
			g_pm_disp_perf_map[i].phase_node_type, g_pm_disp_perf_map[i].phase_method);
		if (phase) {
			snprintf(phase_desc, 64, "%s(%s), %s",
				StlPmMadMethodToText(g_pm_disp_perf_map[i].phase_method),
				StlPmMadAttributeToText(g_pm_disp_perf_map[i].phase_aid),
				StlNodeTypeToText(g_pm_disp_perf_map[i].phase_node_type));
			PmDispatcherPerfEndHelper(phase, phase_desc);
		}
	}
	IB_LOG_INFINI_INFO_FMT("Total DispatchCallback", "%"PRIu64,
		pm->Dispatcher.perf_stats.callback_calc_time);
}

// Copy port counters in STL_PORT_STATUS_RSP to port counters as referenced
//   by PmDispatcherPort_t.pPortImage->StlPortCounters/StlVLPortCounters
static void PmCopyPortStatus(STL_PORT_STATUS_RSP *madp, PmDispatcherPacket_t * disppacket)
{
	uint32 vl, i, vlSelMask;
	size_t size_counters;
	PmCompositePortCounters_t * pCounters = &disppacket->DispPorts[0].pPortImage->StlPortCounters;
	PmCompositeVLCounters_t * pVlCounters = &disppacket->DispPorts[0].pPortImage->StlVLPortCounters[0];
	PmCompositePortCounters_t * pCountersPrev;
#ifndef VIEO_TRACE_DISABLED
	if (disppacket->DispPorts[0].pmportp) {
		PmPort_t *pmportp = disppacket->DispPorts[0].pmportp;
		PmNode_t *pmnodep = pmportp->pmnodep;

		IB_LOG_DEBUG4_FMT(__func__, "%.*s Guid "FMT_U64" LID 0x%x Port %u",
			(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString,
			pmnodep->NodeGUID, PmPacketDlid(disppacket), pmportp->portNum);
	}
#endif

	size_counters = (size_t)&madp->UncorrectableErrors - (size_t)&madp->PortXmitData + 1;
	memcpy( &pCounters->PortXmitData, &madp->PortXmitData, size_counters );
	pCounters->lq.s.LinkQualityIndicator = madp->lq.s.LinkQualityIndicator;

	for (vl = 0, i = 0, vlSelMask = madp->VLSelectMask; (vl < STL_MAX_VLS) && vlSelMask;
			vl++, vlSelMask >>= 1) {
		if (vlSelMask & 0x1) {
			memcpy( &pVlCounters[vl_to_idx(vl)], &madp->VLs[i++], sizeof(struct _vls_pctrs) );
		}
	}

	pCountersPrev = disppacket->DispPorts[0].pPortImagePrev ?
		&disppacket->DispPorts[0].pPortImagePrev->StlPortCounters : NULL;
	if (isErrorInfoNeeded(disppacket->dispnode->pm, pCounters, pCountersPrev)) {
		disppacket->DispPorts[0].dispNodeSwPort->flags.s.NeedsErrorInfo = 1;
		disppacket->dispnode->info.u.s.needErrorInfo = 1;
	}

}	// End of PmCopyPortStatus()
// Copy data port counters in STL_DATA_PORT_COUNTERS_RSP to port counters
//   as referenced by disppacket; VLSelectMask has been checked == 0 if
//   process_vl_counters == 0
static void PmCopyDataPortCounters(STL_DATA_PORT_COUNTERS_RSP *madp, PmDispatcherPacket_t * disppacket)
{
	uint32 i, vl, j, vlSelMask;
	size_t size_counters, size_port;
	STL_DATA_PORT_COUNTERS_RSP * respp = madp;
	PmCompositePortCounters_t * pCounters;
	PmCompositeVLCounters_t * pVlCounters;
	PmDispatcherNode_t * dispnode = disppacket->dispnode;
	PmDispatcherPort_t * dispport;
#ifndef VIEO_TRACE_DISABLED
	PmNode_t *pmnodep = dispnode->info.pmnodep;

	IB_LOG_DEBUG4_FMT(__func__, "%.*s Guid "FMT_U64" LID 0x%x PortSelectMask[3] "FMT_U64" VLSelectMask 0x%08x",
		(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString,
		pmnodep->NodeGUID, PmPacketDlid(disppacket),
		madp->PortSelectMask[3], madp->VLSelectMask);
#endif

	size_port = CalculatePortInPacket(dispnode, disppacket);
	size_counters = (size_t)&madp->Port->PortErrorCounterSummary - (size_t)&madp->Port->PortXmitData;

	// Copy DataPortCounters
	for (i = 0; i < disppacket->numPorts; i++) {
		dispport = &disppacket->DispPorts[i];
		pCounters = &dispport->pPortImage->StlPortCounters;
		pVlCounters = &dispport->pPortImage->StlVLPortCounters[0];
		pCounters->lq.s.LinkQualityIndicator = respp->Port->lq.s.LinkQualityIndicator;

		memcpy(&pCounters->PortXmitData, &respp->Port->PortXmitData, size_counters);
		for ( vl = 0, j = 0, vlSelMask = madp->VLSelectMask; (vl < STL_MAX_VLS) && vlSelMask;
				vl++, vlSelMask >>= 1 ) {
			if (vlSelMask & 0x1) {
				memcpy( &pVlCounters[vl_to_idx(vl)],
					&respp->Port->VLs[j++], sizeof(struct _vls_dpctrs) );
			}
		}
		dispport->pPortImage->u.s.gotDataCntrs = 1;
		// Get Error if sum is non-zero and previous image is invalid
		//  OR get Error if previous image is valid and
		//       previous sum is different than current sum
		if ((respp->Port->PortErrorCounterSummary != 0 && dispport->pPortImagePrev == NULL)
			|| (dispport->pPortImagePrev
				&& (PM_PORT_ERROR_SUMMARY(dispport->pPortImagePrev,
					StlResolutionToShift(pm_config.resolution.LocalLinkIntegrity, RES_ADDER_LLI),
					StlResolutionToShift(pm_config.resolution.LinkErrorRecovery, RES_ADDER_LER)
					) != respp->Port->PortErrorCounterSummary) ) )
		{
			dispport->dispNodeSwPort->flags.s.NeedsError = 1;
			disppacket->dispnode->info.u.s.needError = 1;
		} else if (dispport->pPortImagePrev == NULL
			&& isErrorInfoNeeded(disppacket->dispnode->pm, pCounters, NULL))
		{
			// If the previous Image is invalid get ErrorInfo if to be safe
			disppacket->dispnode->info.u.s.needErrorInfo = 1;
			dispport->dispNodeSwPort->flags.s.NeedsErrorInfo = 1;
		}

		respp = (STL_DATA_PORT_COUNTERS_RSP *)((uint8 *)respp + size_port);
	}

}	// End of PmCopyDataPortCounters()

// Copy error port counters in STL_ERROR_PORT_COUNTERS_RSP to port counters
//   as referenced by disppacket; VLSelectMask has been checked == 0 if
//   process_vl_counters == 0
static void PmCopyErrorPortCounters(STL_ERROR_PORT_COUNTERS_RSP *madp, PmDispatcherPacket_t * disppacket)
{
	uint32 i, vl, j, vlSelMask;
	size_t size_port, size_counters;

	STL_ERROR_PORT_COUNTERS_RSP * respp = madp;
	PmCompositePortCounters_t * pCounters;
	PmCompositeVLCounters_t * pVlCounters;
	PmCompositePortCounters_t * pCountersPrev;
	PmDispatcherPort_t * dispport;
#ifndef VIEO_TRACE_DISABLED
	PmNode_t *pmnodep = disppacket->dispnode->info.pmnodep;

	IB_LOG_DEBUG4_FMT(__func__, "%.*s Guid "FMT_U64" LID 0x%x PortSelectMask[3] "FMT_U64" VLSelectMask 0x%08x",
		(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString,
		pmnodep->NodeGUID, PmPacketDlid(disppacket),
		madp->PortSelectMask[3], madp->VLSelectMask);
#endif

	size_port = CalculatePortInPacket(disppacket->dispnode, disppacket);
	size_counters = (size_t)&madp->Port->UncorrectableErrors - (size_t)&madp->Port->PortRcvConstraintErrors + 1;

	// Copy ErrorPortCounters
	for (i = 0; i < disppacket->numPorts; i++) {
		dispport = &disppacket->DispPorts[i];
		pCounters = &dispport->pPortImage->StlPortCounters;
		pVlCounters = &dispport->pPortImage->StlVLPortCounters[0];

		memcpy(&pCounters->PortRcvConstraintErrors, &respp->Port->PortRcvConstraintErrors, size_counters);
		for (vl = 0, j = 0, vlSelMask = madp->VLSelectMask; (vl < STL_MAX_VLS) && vlSelMask;
				vl++, vlSelMask >>= 1) {
			if (vlSelMask & 0x1) {
				pVlCounters[vl_to_idx(vl)].PortVLXmitDiscards = respp->Port->VLs[j++].PortVLXmitDiscards;
			}
		}
		dispport->pPortImage->u.s.gotErrorCntrs = 1;
		pCountersPrev = dispport->pPortImagePrev ?
			&dispport->pPortImagePrev->StlPortCounters : NULL;
		if (isErrorInfoNeeded(disppacket->dispnode->pm, pCounters, pCountersPrev)) {
			dispport->dispNodeSwPort->flags.s.NeedsErrorInfo = 1;
			disppacket->dispnode->info.u.s.needErrorInfo = 1;
		}

		respp = (STL_ERROR_PORT_COUNTERS_RSP *)((uint8 *)respp + size_port);
	}

}	// End of PmCopyErrorPortCounters()

// Copy port counters in STL2_ALL_COUNTERS_RSP to port counters as referenced
//   by PmDispatcherPort_t.pPortImage->StlPortCounters/StlVLPortCounters
static void PmCopyAllCounters(STL2_ALL_COUNTERS_RSP *madp, PmDispatcherPacket_t * disppacket)
{
	uint32 vl, i, vlSelMask;
	PmCompositePortCounters_t * pCounters = &disppacket->DispPorts[0].pPortImage->StlPortCounters;
	PmCompositeVLCounters_t * pVlCounters = &disppacket->DispPorts[0].pPortImage->StlVLPortCounters[0];
	PmCompositePortCounters_t * pCountersPrev;
#ifndef VIEO_TRACE_DISABLED
	if (disppacket->DispPorts[0].pmportp) {
		PmPort_t *pmportp = disppacket->DispPorts[0].pmportp;
		PmNode_t *pmnodep = pmportp->pmnodep;

		IB_LOG_DEBUG4_FMT(__func__, "%.*s Guid "FMT_U64" LID 0x%x Port %u",
			(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString,
			pmnodep->NodeGUID, PmPacketDlid(disppacket), pmportp->portNum);
	}
#endif

	pCounters->lq.s.LinkQualityIndicator = madp->lq.s.LinkQualityIndicator;

	pCounters->NodeClocks = madp->NodeClocks;

	pCounters->PortXmitData = madp->PortXmitData;
	pCounters->PortRcvData = madp->PortRcvData;
	pCounters->PortXmitPkts = madp->PortXmitPkts;
	pCounters->PortRcvPkts = madp->PortRcvPkts;
	pCounters->PortMulticastXmitPkts = madp->PortMulticastXmitPkts;
	pCounters->PortMulticastRcvPkts = madp->PortMulticastRcvPkts;
	pCounters->PortXmitReliableLTPs = madp->PortXmitReliableLTPs;
	pCounters->PortRcvReliableLTPs = madp->PortRcvReliableLTPs;

	pCounters->PortXmitWait = madp->PortXmitWait;
	pCounters->PortXmitTimeCong = madp->PortXmitTimeCong;
	pCounters->PortXmitWastedBW = madp->PortXmitWastedBW;
	pCounters->PortXmitWaitData = madp->PortXmitWaitData;
	pCounters->PortRcvBubble = madp->PortRcvBubble;
	pCounters->PortRcvConstraintErrors = madp->PortRcvConstraintErrors;
	pCounters->PortRcvSwitchRelayErrors = madp->PortRcvSwitchRelayErrors;
	pCounters->PortXmitDiscards = madp->PortXmitDiscards;
	pCounters->PortXmitConstraintErrors = madp->PortXmitConstraintErrors;
	pCounters->PortRcvRemotePhysicalErrors = madp->PortRcvRemotePhysicalErrors;
	pCounters->LocalLinkIntegrityErrors = madp->LocalLinkIntegrityErrors;
	pCounters->PortRcvErrors = madp->PortRcvErrors;
	pCounters->ExcessiveBufferOverruns = madp->ExcessiveBufferOverruns;
	pCounters->FMConfigErrors = madp->FMConfigErrors;
	pCounters->SwPortCongestion = madp->SwPortCongestion;
	pCounters->PortRcvFECN = madp->PortRcvFECN;
	pCounters->PortRcvBECN = madp->PortRcvBECN;
	pCounters->PortMarkFECN = madp->PortMarkFECN;
	pCounters->LinkErrorRecovery = madp->LinkErrorRecovery;
	pCounters->LinkDowned = madp->LinkDowned;
	pCounters->UncorrectableErrors = madp->UncorrectableErrors;

	for (vl = 0, i = 0, vlSelMask = madp->VLSelectMask; (vl < STL_MAX_VLS) && vlSelMask;
			vl++, vlSelMask >>= 1) {
		if (vlSelMask & 0x1) {
			pVlCounters[vl].PortVLXmitData = madp->VLs[i].PortVLXmitData;
			pVlCounters[vl].PortVLRcvData = madp->VLs[i].PortVLRcvData;
			pVlCounters[vl].PortVLXmitPkts = madp->VLs[i].PortVLXmitPkts;
			pVlCounters[vl].PortVLRcvPkts = madp->VLs[i].PortVLRcvPkts;
			pVlCounters[vl].PortVLXmitWait = madp->VLs[i].PortVLXmitWait;
			pVlCounters[vl].PortVLXmitTimeCong = madp->VLs[i].PortVLXmitTimeCong;
			pVlCounters[vl].PortVLXmitWastedBW = madp->VLs[i].PortVLXmitWastedBW;
			pVlCounters[vl].PortVLXmitWaitData = madp->VLs[i].PortVLXmitWaitData;
			pVlCounters[vl].PortVLRcvBubble = madp->VLs[i].PortVLRcvBubble;

			pVlCounters[vl].PortVLXmitDiscards = madp->VLs[i].PortVLXmitDiscards;
			pVlCounters[vl].SwPortVLCongestion = madp->VLs[i].SwPortVLCongestion;
			pVlCounters[vl].PortVLRcvFECN = madp->VLs[i].PortVLRcvFECN;
			pVlCounters[vl].PortVLRcvBECN = madp->VLs[i].PortVLRcvBECN;
			pVlCounters[vl].PortVLMarkFECN = madp->VLs[i].PortVLMarkFECN;
			i++;
		}
	}

	pCountersPrev = disppacket->DispPorts[0].pPortImagePrev ?
		&disppacket->DispPorts[0].pPortImagePrev->StlPortCounters : NULL;
	if (isErrorInfoNeeded(disppacket->dispnode->pm, pCounters, pCountersPrev)) {
		disppacket->DispPorts[0].dispNodeSwPort->flags.s.NeedsErrorInfo = 1;
		disppacket->dispnode->info.u.s.needErrorInfo = 1;
	}
}	// End of PmCopyAllCounters()

// Copy data port counters in STL2_FREQUENT_COUNTERS_RSP to port counters
//   as referenced by disppacket; VLSelectMask has been checked == 0 if
//   process_vl_counters == 0
static void PmCopyFrequentCounters(STL2_FREQUENT_COUNTERS_RSP *madp, PmDispatcherPacket_t * disppacket)
{
	uint32 i, vl, j, vlSelMask;
	STL2_FREQUENT_COUNTERS_PORT *port = &madp->Ports[0];
	PmCompositePortCounters_t * pCounters;
	PmCompositeVLCounters_t * pVlCounters;
	PmDispatcherPort_t * dispport;
#ifndef VIEO_TRACE_DISABLED
	PmNode_t *pmnodep = disppacket->dispnode->info.pmnodep;

	IB_LOG_DEBUG4_FMT(__func__, "%.*s Guid "FMT_U64" LID 0x%x PortSelectMask[3] "FMT_U64" VLSelectMask 0x%08x",
		(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString,
		pmnodep->NodeGUID, PmPacketDlid(disppacket),
		madp->PortSelectMask[3], madp->VLSelectMask);
#endif

	// Copy FrequentCounters
	for (i = 0; i < disppacket->numPorts; i++) {
		dispport = &disppacket->DispPorts[i];
		pCounters = &dispport->pPortImage->StlPortCounters;
		pVlCounters = &dispport->pPortImage->StlVLPortCounters[0];

		pCounters->NodeClocks = madp->NodeClocks;

		pCounters->PortXmitData = port->PortXmitData;
		pCounters->PortRcvData = port->PortRcvData;
		pCounters->PortXmitPkts = port->PortXmitPkts;
		pCounters->PortRcvPkts = port->PortRcvPkts;
		pCounters->PortMulticastXmitPkts = port->PortMulticastXmitPkts;
		pCounters->PortMulticastRcvPkts = port->PortMulticastRcvPkts;
		pCounters->PortXmitReliableLTPs = port->PortXmitReliableLTPs;
		pCounters->PortRcvReliableLTPs = port->PortRcvReliableLTPs;

		pCounters->PortXmitWait = port->PortXmitWait;
		pCounters->PortXmitTimeCong = port->PortXmitTimeCong;
		pCounters->PortXmitWastedBW = port->PortXmitWastedBW;
		pCounters->PortXmitWaitData = port->PortXmitWaitData;
		pCounters->PortRcvBubble = port->PortRcvBubble;
		pCounters->lq.s.LinkQualityIndicator = port->lq.s.LinkQualityIndicator;

		for ( vl = 0, j = 0, vlSelMask = madp->VLSelectMask; (vl < STL_MAX_VLS) && vlSelMask;
				vl++, vlSelMask >>= 1 ) {
			if (vlSelMask & 0x1) {
				pVlCounters[vl].PortVLXmitData = port->VLs[j].PortVLXmitData;
				pVlCounters[vl].PortVLRcvData = port->VLs[j].PortVLRcvData;
				pVlCounters[vl].PortVLXmitPkts = port->VLs[j].PortVLXmitPkts;
				pVlCounters[vl].PortVLRcvPkts = port->VLs[j].PortVLRcvPkts;
				pVlCounters[vl].PortVLXmitWait = port->VLs[j].PortVLXmitWait;
				pVlCounters[vl].PortVLXmitTimeCong = port->VLs[j].PortVLXmitTimeCong;
				pVlCounters[vl].PortVLXmitWastedBW = port->VLs[j].PortVLXmitWastedBW;
				pVlCounters[vl].PortVLXmitWaitData = port->VLs[j].PortVLXmitWaitData;
				pVlCounters[vl].PortVLRcvBubble = port->VLs[j].PortVLRcvBubble;
				j++;
			}
		}
		dispport->pPortImage->u.s.gotDataCntrs = 1;

		// Get InFrequent if sum is non-zero and previous image is invalid
		//  OR get Error if previous image is valid and
		//       previous sum is different than current sum
		if ((port->InfrequentCounterSummary != 0 && dispport->pPortImagePrev == NULL)
			|| (dispport->pPortImagePrev
				&& (PM_INFREQUENT_COUNTER_SUMMARY(dispport->pPortImagePrev,
					StlResolutionToShift(pm_config.resolution.LocalLinkIntegrity, RES_ADDER_LLI),
					StlResolutionToShift(pm_config.resolution.LinkErrorRecovery, RES_ADDER_LER)
					) != port->InfrequentCounterSummary) ) )
		{
			dispport->dispNodeSwPort->flags.s.NeedsError = 1;
			disppacket->dispnode->info.u.s.needError = 1;
		} else if (dispport->pPortImagePrev == NULL
			&& isErrorInfoNeeded(disppacket->dispnode->pm, pCounters, NULL))
		{
			// If the previous Image is invalid get ErrorInfo if to be safe
			disppacket->dispnode->info.u.s.needErrorInfo = 1;
			dispport->dispNodeSwPort->flags.s.NeedsErrorInfo = 1;
		}

		port = (STL2_FREQUENT_COUNTERS_PORT *)&port->VLs[j];
	}

}	// End of PmCopyFrequentCounters()

// Copy error port counters in STL_ERROR_PORT_COUNTERS_RSP to port counters
//   as referenced by disppacket; VLSelectMask has been checked == 0 if
//   process_vl_counters == 0
static void PmCopyInfrequentCounters(STL2_INFREQUENT_COUNTERS_RSP *madp, PmDispatcherPacket_t * disppacket)
{
	uint32 i, vl, j, vlSelMask;

	STL2_INFREQUENT_COUNTERS_PORT *port = &madp->Ports[0];
	PmCompositePortCounters_t * pCounters;
	PmCompositePortCounters_t * pCountersPrev;
	PmCompositeVLCounters_t * pVlCounters;
	PmDispatcherPort_t * dispport;
#ifndef VIEO_TRACE_DISABLED
	PmNode_t *pmnodep = disppacket->dispnode->info.pmnodep;

	IB_LOG_DEBUG4_FMT(__func__, "%.*s Guid "FMT_U64" LID 0x%x PortSelectMask[3] "FMT_U64" VLSelectMask 0x%08x",
		(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString,
		pmnodep->NodeGUID, PmPacketDlid(disppacket),
		madp->PortSelectMask[3], madp->VLSelectMask);
#endif

	// Copy InfrequentCounters
	for (i = 0; i < disppacket->numPorts; i++) {
		dispport = &disppacket->DispPorts[i];
		pCounters = &dispport->pPortImage->StlPortCounters;
		pVlCounters = &dispport->pPortImage->StlVLPortCounters[0];

		pCounters->SwPortCongestion = port->SwPortCongestion;
		pCounters->PortRcvFECN = port->PortRcvFECN;
		pCounters->PortRcvBECN = port->PortRcvBECN;
		pCounters->PortMarkFECN = port->PortMarkFECN;
		pCounters->PortRcvConstraintErrors = port->PortRcvConstraintErrors;
		pCounters->PortRcvSwitchRelayErrors = port->PortRcvSwitchRelayErrors;
		pCounters->PortXmitDiscards = port->PortXmitDiscards;
		pCounters->PortXmitConstraintErrors = port->PortXmitConstraintErrors;
		pCounters->PortRcvRemotePhysicalErrors = port->PortRcvRemotePhysicalErrors;
		pCounters->LocalLinkIntegrityErrors = port->LocalLinkIntegrityErrors;
		pCounters->PortRcvErrors = port->PortRcvErrors;
		pCounters->ExcessiveBufferOverruns = port->ExcessiveBufferOverruns;
		pCounters->FMConfigErrors = port->FMConfigErrors;
		pCounters->LinkErrorRecovery = port->LinkErrorRecovery;
		pCounters->LinkDowned = port->LinkDowned;
		pCounters->UncorrectableErrors = port->UncorrectableErrors;

		for (vl = 0, j = 0, vlSelMask = madp->VLSelectMask; (vl < STL_MAX_VLS) && vlSelMask;
				vl++, vlSelMask >>= 1) {
			if (vlSelMask & 0x1) {
				pVlCounters[vl].SwPortVLCongestion = port->VLs[j].SwPortVLCongestion;
				pVlCounters[vl].PortVLRcvFECN = port->VLs[j].PortVLRcvFECN;
				pVlCounters[vl].PortVLRcvBECN = port->VLs[j].PortVLRcvBECN;
				pVlCounters[vl].PortVLMarkFECN = port->VLs[j].PortVLMarkFECN;
				pVlCounters[vl].PortVLXmitDiscards = port->VLs[j].PortVLXmitDiscards;
				j++;
			}
		}
		dispport->pPortImage->u.s.gotErrorCntrs = 1;

		pCountersPrev = dispport->pPortImagePrev ?
			&dispport->pPortImagePrev->StlPortCounters : NULL;
		if (isErrorInfoNeeded(disppacket->dispnode->pm, pCounters, pCountersPrev)) {
			dispport->dispNodeSwPort->flags.s.NeedsErrorInfo = 1;
			disppacket->dispnode->info.u.s.needErrorInfo = 1;
		}

		port = (STL2_INFREQUENT_COUNTERS_PORT *)&port->VLs[j];
	}

}	// End of PmCopyInfrequentCounters()
static void PmCopyErrorInfo(STL_ERROR_INFO_RSP *madp, PmDispatcherPacket_t * disppacket)
{
	uint32 i;

	PmCompositeErrorInfo_t * pErrorInfo;
	PmDispatcherPort_t * dispport;
#ifndef VIEO_TRACE_DISABLED
	PmNode_t *pmnodep = disppacket->dispnode->info.pmnodep;

	IB_LOG_DEBUG4_FMT(__func__, "%.*s Guid "FMT_U64" LID 0x%x PortSelectMask[3] "FMT_U64"",
		(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString,
		pmnodep->NodeGUID, PmPacketDlid(disppacket), madp->PortSelectMask[3]);
#endif

	// Copy ErrorInfo
	for (i = 0; i < disppacket->numPorts; i++) {
		dispport = &disppacket->DispPorts[i];
		pErrorInfo = &dispport->pPortImage->ErrorInfo;

		memcpy(pErrorInfo, &madp->Port[i], sizeof(PmCompositeErrorInfo_t));

		if (isErrorInfoStatusSet(pErrorInfo)) {
			dispport->pPortImage->u.s.gotErrorInfo = 1; // We go an ErrorInfo with Status Set

			dispport->dispNodeSwPort->flags.s.NeedsClearErrorInfo = 1;
			disppacket->dispnode->info.u.s.needClearErrorInfo = 1;
		}
	}

}	// End of PmCopyErrorInfo()
// -------------------------------------------------------------------------
// PMA Outbound Mad processing
// -------------------------------------------------------------------------

// dlid is supplied per request (the LID of the port being queried) rather than
// read from shared PmNode state, so concurrent dispatches can't corrupt it.
static void PmSetMadAddressAndTid(Pm_t *pm, PmNode_t *pmnodep, STL_LID dlid, cntxt_entry_t *entry)
{
	entry->mad.addrInfo.sl = pmnodep->sl;
	entry->mad.addrInfo.slid = pm->pm_slid;
	entry->mad.addrInfo.dlid = dlid;	// always set,used by redirect retry
	entry->mad.addrInfo.pkey = pmnodep->pkey;
	entry->mad.addrInfo.destqp = pmnodep->qpn;
	entry->mad.addrInfo.qkey = pmnodep->qkey;

	(void) mai_alloc_tid(hpma, MAD_CV_PERF, &entry->mad.base.tid);
	IB_LOG_DEBUG2LX("send MAD tid:", entry->mad.base.tid);
}

// returns NULL if unable to allocate an entry.  Since entry pool is pre-sized
// errors allocating the entry are unexpected.
static cntxt_entry_t *PmInitMad(Pm_t *pm, PmNode_t *pmnodep, STL_LID dlid,
			uint8 method, uint32 attr, uint32 modifier)
{
    cntxt_entry_t *entry=NULL;

    if ((entry = cs_cntxt_get_nolock(NULL, &pm->Dispatcher.cntx, FALSE)) == NULL) {
        // could not get a context
        IB_LOG_ERROR0("Error allocating an PM async send/rcv context");
        //cntxt_cb(NULL, VSTATUS_BAD, cntxt_data, NULL);
		return NULL;	// let caller handle it, doing a callback could be recursive and cause a deep stack
	}

	STL_BasicMadInit(&entry->mad, MAD_CV_PERF, method, attr, modifier,
					pm->pm_slid, dlid, pmnodep->sl);

	PmSetMadAddressAndTid(pm, pmnodep, dlid, entry);

	if (g_pmDebugPerf) {
		PmDispatcherPerfCalcStart(pm, &entry->mad, pmnodep);
	}
	return entry;
}

typedef struct PmVPortQueryCtx_s {
	Pm_t		*pm;
	PmNode_t	*pmnodep;
	PmVPort_t	*pmvportp;
} PmVPortQueryCtx_t;

static void
PmVPortQueryComplete(Pm_t *pm)
{
	DEBUG_ASSERT(pm->Dispatcher.numOutstandingVPortQueries);
	if (--pm->Dispatcher.numOutstandingVPortQueries == 0 &&
		!pm->Dispatcher.vportSweepIssuing && !pm->Dispatcher.vportSweepPosted) {
		pm->Dispatcher.vportSweepPosted = 1;
		vs_event_post(&pm->Dispatcher.vportSweepDone, VEVENT_WAKE_ONE, (Eventset_t)1);
	}
}

// Returns NULL if unable to allocate a context entry.  This intentionally does
// not use PmSetMadAddressAndTid(), which overwrites the destination with the
// physical-node LID needed by the physical-port dispatcher.
static cntxt_entry_t *
PmInitVPortMad(Pm_t *pm, PmNode_t *pmnodep, STL_LID vportLid,
	uint8 method, uint32 attr, uint32 modifier)
{
	cntxt_entry_t *entry;

	// No per-request log on failure: the caller records it and the sweep
	// emits one summary per physical node (see PmVPortRecordFailure()).
	entry = cs_cntxt_get_nolock(NULL, &pm->Dispatcher.cntx, FALSE);
	if (!entry)
		return NULL;

	STL_BasicMadInit(&entry->mad, MAD_CV_PERF, method, attr, modifier,
		pm->pm_slid, vportLid, pmnodep->sl);
	entry->mad.addrInfo.sl = pmnodep->sl;
	entry->mad.addrInfo.slid = pm->pm_slid;
	entry->mad.addrInfo.dlid = vportLid;
	entry->mad.addrInfo.pkey = pmnodep->pkey;
	entry->mad.addrInfo.destqp = pmnodep->qpn;
	entry->mad.addrInfo.qkey = pmnodep->qkey;
	DEBUG_ASSERT(entry->mad.addrInfo.dlid == vportLid);
	(void)mai_alloc_tid(hpma, MAD_CV_PERF, &entry->mad.base.tid);
	IB_LOG_DEBUG2LX("send VPort MAD tid:", entry->mad.base.tid);

	return entry;
}

// Record a failed VPortCounters query against its physical node.  Only the
// first failure per node per pass is kept in full; the sweep logs a single
// summary per node afterwards, so a PMA outage on a host with many VPorts
// produces one line per node per sweep rather than one per VPort.
static void
PmVPortRecordFailure(PmNode_t *pmnodep, PmVPort_t *pmvportp,
	const char *reason, Status_t detail)
{
	if (pmnodep->vportFailed++ == 0) {
		pmnodep->vportFailReason = reason;
		pmnodep->vportFailStatus = detail;
		pmnodep->vportFailGuid = pmvportp->portGuid;
		pmnodep->vportFailIndex = pmvportp->vportIndex;
		pmnodep->vportFailLid = pmvportp->lid;
	}
}

static void
PmVPortCountersCallback(cntxt_entry_t *entry, Status_t status, void *data, Mai_t *mad)
{
	PmVPortQueryCtx_t *query = (PmVPortQueryCtx_t *)data;
	PmVPort_t *pmvportp = query->pmvportp;
	Pm_t *pm = query->pm;
	uint32 i;

	// Failures are not logged here; see PmVPortRecordFailure().
	if (status != VSTATUS_OK || !mad) {
		PmVPortRecordFailure(query->pmnodep, pmvportp,
			"request failed or timed out", status);
		pmvportp->lastErrStatus = status;
		pm->Dispatcher.numFailedVPortQueries++;
	} else if (mad->base.status != MAD_STATUS_SUCCESS) {
		PmVPortRecordFailure(query->pmnodep, pmvportp,
			"PMA reply with bad MAD status", (Status_t)mad->base.status);
		pmvportp->lastErrStatus = VSTATUS_BAD;
		pm->Dispatcher.numFailedVPortQueries++;
	} else if (mad->base.aid != STL_PM_ATTRIB_ID_VPORT_COUNTERS) {
		PmVPortRecordFailure(query->pmnodep, pmvportp,
			"PMA reply with wrong attribute", (Status_t)mad->base.aid);
		pmvportp->lastErrStatus = VSTATUS_BAD;
		pm->Dispatcher.numFailedVPortQueries++;
	} else if (mad->datasize < (int16_t)sizeof(STL_VPORT_COUNTERS)) {
		/*
		 * mad->datasize is the payload length actually received (set by the
		 * MAD receive path); the rest of mad->data is zero fill.  Reading the
		 * counters from a truncated reply would record zeros as real values
		 * and corrupt the deltas, so count it as a failed query instead.
		 */
		PmVPortRecordFailure(query->pmnodep, pmvportp,
			"PMA reply too short", (Status_t)mad->datasize);
		pmvportp->lastErrStatus = VSTATUS_BAD;
		pm->Dispatcher.numFailedVPortQueries++;
	} else {
		STL_VPORT_COUNTERS *rsp = (STL_VPORT_COUNTERS *)&mad->data;

		BSWAP_STL_VPORT_COUNTERS(rsp);
		memcpy(pmvportp->prevCtr, pmvportp->currCtr, sizeof(pmvportp->prevCtr));
		pmvportp->currCtr[0] = rsp->PortXmitData;
		pmvportp->currCtr[1] = rsp->PortRcvData;
		pmvportp->currCtr[2] = rsp->PortXmitPkts;
		pmvportp->currCtr[3] = rsp->PortRcvPkts;
		pmvportp->currCtr[4] = rsp->PortUnicastXmitPkts;
		pmvportp->currCtr[5] = rsp->PortUnicastRcvPkts;
		pmvportp->currCtr[6] = rsp->PortMultiCastXmitPkts;
		pmvportp->currCtr[7] = rsp->PortMultiCastRcvPkts;
		pmvportp->currCtr[8] = rsp->PortRelayErrors;
		for (i = 0; i < PM_VPORT_COUNTER_COUNT; ++i)
			pmvportp->deltaCtr[i] = (int64)pmvportp->currCtr[i] - (int64)pmvportp->prevCtr[i];
		pmvportp->lastErrStatus = VSTATUS_OK;
	}

	cs_cntxt_retire_nolock(entry, &pm->Dispatcher.cntx);
	PmVPortQueryComplete(pm);
	vs_pool_free(&pm_pool, query);
}

// On success a Get(VPortCounters) is sent to the VPort's own LID.
// The destination LID selects the sole VPort instance; CounterSelect is only
// meaningful to Set and is zero on a Get.  The request carries a full, zeroed
// STL_VPORT_COUNTERS body, the same shape opapmaquery sends, because that is
// the only shape known to be answered by VPort LIDs on a CN5000 fabric (a
// bodyless 24-byte request, as used for Get(ClassPortInfo), timed out on every
// sweep for every VPort while opapmaquery's request succeeded).
// The context layer matches the response on its SLID, which is the request DLID:
// the HFI firmware answers a request sent to a VPort LID with that VPort LID as
// the response SLID, so no expected-SLID override is needed.
static Status_t
PmSendGetVPortCounters(Pm_t *pm, PmNode_t *pmnodep, PmVPort_t *pmvportp)
{
	PmVPortQueryCtx_t *query;
	cntxt_entry_t *entry;
	Status_t status;

	status = vs_pool_alloc(&pm_pool, sizeof(*query), (void *)&query);
	if (status != VSTATUS_OK || !query) {
		// Recorded and summarized per node by the caller.
		pmvportp->lastErrStatus = (status != VSTATUS_OK) ? status : VSTATUS_NOMEM;
		return VSTATUS_NOT_FOUND;
	}
	query->pm = pm;
	query->pmnodep = pmnodep;
	query->pmvportp = pmvportp;

	entry = PmInitVPortMad(pm, pmnodep, pmvportp->lid, MMTHD_GET,
		STL_PM_ATTRIB_ID_VPORT_COUNTERS, 0);
	if (!entry) {
		pmvportp->lastErrStatus = VSTATUS_NOMEM;
		vs_pool_free(&pm_pool, query);
		return VSTATUS_NOT_FOUND;
	}

	INCREMENT_PM_COUNTER(pmCounterGetVPortCounters);
	/* PmInitVPortMad() leaves mad.data zeroed, so the body is all zero. */
	entry->mad.datasize = sizeof(STL_VPORT_COUNTERS);
	IB_LOG_DEBUG1_FMT(__func__, "%.*s Guid "FMT_U64" VPort GUID "FMT_U64" LID 0x%x Index %u",
		(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString,
		pmnodep->NodeGUID, pmvportp->portGuid, pmvportp->lid, pmvportp->vportIndex);
	cs_cntxt_set_callback(entry, PmVPortCountersCallback, query);
	if (VSTATUS_OK == PmDispatcherSend(pm, entry))
		return VSTATUS_OK;

	cs_cntxt_retire_nolock(entry, &pm->Dispatcher.cntx);
	pmvportp->lastErrStatus = VSTATUS_NOT_FOUND;
	vs_pool_free(&pm_pool, query);
	return VSTATUS_NOT_FOUND;
}

// caller must retire entry on failure
static __inline Status_t PmDispatcherSend(Pm_t *pm, cntxt_entry_t *entry)
{
	// Alternative for send failures is to ignore them and let timeout fire
	// (void)cs_cntxt_send_mad_nolock (entry, &pm->Dispatcher.cntx);
	// return VSTATUS_OK;
    return cs_cntxt_send_mad_nolock (entry, &pm->Dispatcher.cntx);
}

// on success a Get(ClassPortInfo) has been sent and Dispatcher.cntx is
// ready to process the response
// On failure, no request nor context entry is outstanding.
static Status_t PmSendGetClassPortInfo(Pm_t *pm, PmDispatcherNode_t *dispnode)
{
	cntxt_entry_t *entry;
	PmNode_t *pmnodep = dispnode->info.pmnodep;

    INCREMENT_PM_COUNTER(pmCounterGetClassPortInfo);
	entry = PmInitMad(pm, pmnodep, dispnode->info.dispatchLid, MMTHD_GET, STL_PM_ATTRIB_ID_CLASS_PORTINFO, 0);
	if (! entry)
		goto fail;

	entry->mad.datasize = 0;
	// fill in rest of entry->mad.data as needed

	IB_LOG_DEBUG1_FMT(__func__,"%.*s Guid "FMT_U64" LID 0x%x",
		(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString,
		pmnodep->NodeGUID, entry->mad.addrInfo.dlid);

	cs_cntxt_set_callback(entry, DispatchNodeCallback, dispnode);
	if (VSTATUS_OK ==  PmDispatcherSend(pm, entry))
		return VSTATUS_OK;
fail:
	PmFailNodeQuery(entry, dispnode, MMTHD_GET, STL_PM_ATTRIB_ID_CLASS_PORTINFO);
	return VSTATUS_NOT_FOUND;	// no work started
}

void setPortSelectMask(uint64 *selectMask, uint8 portNum, boolean clear)
{
	// selectMask points to an array of 4 uint64s representing sel mask

	int index;
    if (clear) memset(&selectMask[0], 0, 4 * sizeof(uint64));

	// find index
	index = (3 - (portNum / 64));

	selectMask[index] |= (uint64)(1) << (portNum - (64 * (3 - index)));

	return;
}

// on success a Set(PortCounters) has been sent and Dispatcher.cntx is
// ready to process the response
// On failure, no request nor context entry is outstanding.
static Status_t PmSendClearPortStatus(Pm_t *pm, PmDispatcherNode_t *dispnode,
                                        PmDispatcherPacket_t *disppacket)
{
	cntxt_entry_t *entry;
	PmNode_t *pmnodep = dispnode->info.pmnodep;
	STL_LID dlid = PmPacketDlid(disppacket);
	STL_CLEAR_PORT_STATUS *p;

	// only called if we successfully got port counters
	DEBUG_ASSERT(disppacket->DispPorts[0].pPortImage->u.s.gotDataCntrs || disppacket->DispPorts[0].pPortImage->u.s.gotErrorCntrs);

	INCREMENT_PM_COUNTER(pmCounterSetClearPortStatus);
	entry = PmInitMad(pm, pmnodep, dlid, MMTHD_SET, STL_PM_ATTRIB_ID_CLEAR_PORT_STATUS, 1 << 24);
	if (! entry)
		goto fail;

	entry->mad.datasize = sizeof(STL_CLEAR_PORT_STATUS);
	// fill in rest of entry->mad.data as needed
	p = (STL_CLEAR_PORT_STATUS *)&entry->mad.data;
	memset(p, 0, sizeof(STL_CLEAR_PORT_STATUS));
	memcpy(p->PortSelectMask, disppacket->PortSelectMask, STL_PORT_SELECTMASK_SIZE);
	p->CounterSelectMask.AsReg32 = disppacket->DispPorts[0].pPortImage->clearSelectMask.AsReg32;

	IB_LOG_DEBUG1_FMT(__func__, "%.*s Guid "FMT_U64" LID 0x%x PortSelectMask[3] "FMT_U64" SelMask 0x%04x",
		(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString,
		pmnodep->NodeGUID, entry->mad.addrInfo.dlid, p->PortSelectMask[3], p->CounterSelectMask.AsReg32);

	BSWAP_STL_CLEAR_PORT_STATUS_REQ(p);

	cs_cntxt_set_callback(entry, DispatchPacketCallback, disppacket);
	if (VSTATUS_OK ==  PmDispatcherSend(pm, entry))
		return VSTATUS_OK;
fail:
	PmFailPacketClear(entry, disppacket, MMTHD_SET, STL_PM_ATTRIB_ID_CLEAR_PORT_STATUS);
	return VSTATUS_NOT_FOUND;	// no work started
}

// on success a Get(PortStatus) has been sent and Dispatcher.cntx is
// ready to process the response
// On failure, no request nor context entry is outstanding.
static Status_t PmSendGetPortStatus(Pm_t *pm, PmDispatcherNode_t *dispnode,
                                    PmDispatcherPacket_t *disppacket)
{
	cntxt_entry_t *entry;
	PmNode_t *pmnodep = dispnode->info.pmnodep;
	STL_LID dlid = PmPacketDlid(disppacket);
	STL_PORT_STATUS_REQ *p;

	INCREMENT_PM_COUNTER(pmCounterGetPortStatus);
	entry = PmInitMad(pm, pmnodep, dlid, MMTHD_GET, STL_PM_ATTRIB_ID_PORT_STATUS, (disppacket->numPorts) << 24);
	if (! entry)
		goto fail;

	entry->mad.datasize = sizeof(STL_PORT_STATUS_REQ);
	// fill in rest of entry->mad.data as needed
	p = (STL_PORT_STATUS_REQ *)entry->mad.data;
	p->PortNumber = (disppacket->DispPorts[0].pmportp) ? disppacket->DispPorts[0].pmportp->portNum : 0; 
	p->VLSelectMask = disppacket->VLSelectMask;
	memset(p->Reserved, 0, sizeof(p->Reserved));

	IB_LOG_DEBUG1_FMT(__func__, "%.*s Guid "FMT_U64" LID 0x%x Port %d",
		(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString,
		pmnodep->NodeGUID, entry->mad.addrInfo.dlid, disppacket->DispPorts[0].pmportp->portNum);

	BSWAP_STL_PORT_STATUS_REQ(p);

	cs_cntxt_set_callback(entry, DispatchPacketCallback, disppacket);
	if (VSTATUS_OK ==  PmDispatcherSend(pm, entry))
		return VSTATUS_OK;
fail:
	PmFailPacketQuery(entry, disppacket, MMTHD_GET, STL_PM_ATTRIB_ID_PORT_STATUS);
	return VSTATUS_NOT_FOUND;	// no work started

}	// End of PmSendGetPortStatus()

// on success a Get(DataPortCounters) has been sent and Dispatcher.cntx is
// ready to process the response
// On failure, no request nor context entry is outstanding.
static Status_t PmSendGetDataPortCounters(Pm_t *pm, PmDispatcherNode_t *dispnode,
                                          PmDispatcherPacket_t *disppacket)
{
	cntxt_entry_t *entry;
	PmNode_t *pmnodep = dispnode->info.pmnodep;
	STL_LID dlid = PmPacketDlid(disppacket);
	STL_DATA_PORT_COUNTERS_REQ *p;

	INCREMENT_PM_COUNTER(pmCounterGetDataPortCounters);
	entry = PmInitMad(pm, pmnodep, dlid, MMTHD_GET, STL_PM_ATTRIB_ID_DATA_PORT_COUNTERS, (disppacket->numPorts) << 24);
	if (! entry)
		goto fail;

	entry->mad.datasize = sizeof(STL_DATA_PORT_COUNTERS_REQ);
	// fill in rest of entry->mad.data as needed
	p = (STL_DATA_PORT_COUNTERS_REQ *)entry->mad.data;
	memcpy(p->PortSelectMask, disppacket->PortSelectMask, STL_PORT_SELECTMASK_SIZE);
	p->VLSelectMask = disppacket->VLSelectMask;
	p->res.s.LocalLinkIntegrityResolution = StlResolutionToShift(pm_config.resolution.LocalLinkIntegrity, RES_ADDER_LLI);
	p->res.s.LinkErrorRecoveryResolution = StlResolutionToShift(pm_config.resolution.LinkErrorRecovery, RES_ADDER_LER);

	IB_LOG_DEBUG1_FMT(__func__, "%.*s Guid "FMT_U64" LID 0x%x PortSelectMask[3]: "FMT_U64,
		(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString,
		pmnodep->NodeGUID, entry->mad.addrInfo.dlid, p->PortSelectMask[3]);

	BSWAP_STL_DATA_PORT_COUNTERS_REQ(p);

	cs_cntxt_set_callback(entry, DispatchPacketCallback, disppacket);
	if (VSTATUS_OK ==  PmDispatcherSend(pm, entry))
		return VSTATUS_OK;
fail:
	PmFailPacketQuery(entry, disppacket, MMTHD_GET, STL_PM_ATTRIB_ID_DATA_PORT_COUNTERS);
	return VSTATUS_NOT_FOUND;	// no work started

}	// End of PmSendGetDataPortCounters()

// on success a Get(ErrorPortCounters) has been sent and Dispatcher.cntx is
// ready to process the response
// On failure, no request nor context entry is outstanding.
static Status_t PmSendGetErrorPortCounters(Pm_t *pm, PmDispatcherNode_t *dispnode,
                                           PmDispatcherPacket_t *disppacket)
{
	cntxt_entry_t *entry;
	PmNode_t *pmnodep = dispnode->info.pmnodep;
	STL_LID dlid = PmPacketDlid(disppacket);
	STL_ERROR_PORT_COUNTERS_REQ *p;

	INCREMENT_PM_COUNTER(pmCounterGetErrorPortCounters);
	entry = PmInitMad(pm, pmnodep, dlid, MMTHD_GET, STL_PM_ATTRIB_ID_ERROR_PORT_COUNTERS, (disppacket->numPorts) << 24);
	if (! entry)
		goto fail;

	entry->mad.datasize = sizeof(STL_ERROR_PORT_COUNTERS_REQ);
	// fill in rest of entry->mad.data as needed
	p = (STL_ERROR_PORT_COUNTERS_REQ *)entry->mad.data;
	memcpy(p->PortSelectMask, disppacket->PortSelectMask, STL_PORT_SELECTMASK_SIZE);
	p->VLSelectMask = disppacket->VLSelectMask;

	IB_LOG_DEBUG1_FMT(__func__, "%.*s Guid "FMT_U64" LID 0x%x PortSelectMask[3]: "FMT_U64" VLSelectMask 0x%08x",
		(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString,
		pmnodep->NodeGUID, entry->mad.addrInfo.dlid, p->PortSelectMask[3], p->VLSelectMask);

	BSWAP_STL_ERROR_PORT_COUNTERS_REQ(p);

	cs_cntxt_set_callback(entry, DispatchPacketCallback, disppacket);
	if (VSTATUS_OK ==  PmDispatcherSend(pm, entry))
		return VSTATUS_OK;
fail:
	PmFailPacketQuery(entry, disppacket, MMTHD_GET, STL_PM_ATTRIB_ID_ERROR_PORT_COUNTERS);
	return VSTATUS_NOT_FOUND;	// no work started

}	// End of PmSendGetErrorPortCounters()

// on success a Get(AllCounters) has been sent and Dispatcher.cntx is
// ready to process the response
// On failure, no request nor context entry is outstanding.
static Status_t PmSendGetAllCounters(Pm_t *pm, PmDispatcherNode_t *dispnode, PmDispatcherPacket_t *disppacket)
{
	cntxt_entry_t *entry;
	PmNode_t *pmnodep = dispnode->info.pmnodep;
	STL_LID dlid = PmPacketDlid(disppacket);
	STL2_ALL_COUNTERS_REQ *p;

	INCREMENT_PM_COUNTER(pmCounterGetAllCounters);
	entry = PmInitMad(pm, pmnodep, dlid, MMTHD_GET, STL_PM_ATTRIB_ID_ALL_COUNTERS, (disppacket->numPorts) << 24);
	if (!entry)
		goto fail;

	entry->mad.datasize = sizeof(STL2_ALL_COUNTERS_REQ);
	// fill in rest of entry->mad.data as needed
	p = (STL2_ALL_COUNTERS_REQ *)entry->mad.data;
	p->PortNumber = (disppacket->DispPorts[0].pmportp) ? disppacket->DispPorts[0].pmportp->portNum : 0;
	p->VLSelectMask = disppacket->VLSelectMask;
	memset(p->Reserved, 0, sizeof(p->Reserved));

	IB_LOG_DEBUG1_FMT(__func__, "%.*s Guid "FMT_U64" LID 0x%x Port %d",
		(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString,
		pmnodep->NodeGUID, entry->mad.addrInfo.dlid, disppacket->DispPorts[0].pmportp->portNum);

	BSWAP_STL2_ALL_COUNTERS_REQ(p);

	cs_cntxt_set_callback(entry, DispatchPacketCallback, disppacket);
	if (VSTATUS_OK ==  PmDispatcherSend(pm, entry))
		return VSTATUS_OK;
fail:
	PmFailPacketQuery(entry, disppacket, MMTHD_GET, STL_PM_ATTRIB_ID_ALL_COUNTERS);
	return VSTATUS_NOT_FOUND;   // no work started

}   // End of PmSendGetAllCounters()

// on success a Get(FrequentCounters) has been sent and Dispatcher.cntx is
// ready to process the response
// On failure, no request nor context entry is outstanding.
static Status_t PmSendGetFrequentCounters(Pm_t *pm, PmDispatcherNode_t *dispnode, PmDispatcherPacket_t *disppacket)
{
	cntxt_entry_t *entry;
	PmNode_t *pmnodep = dispnode->info.pmnodep;
	STL_LID dlid = PmPacketDlid(disppacket);
	STL2_FREQUENT_COUNTERS_REQ *p;

	INCREMENT_PM_COUNTER(pmCounterGetFrequentCounters);
	entry = PmInitMad(pm, pmnodep, dlid, MMTHD_GET, STL_PM_ATTRIB_ID_FREQUENT_COUNTERS, (disppacket->numPorts) << 24);
	if (!entry)
		goto fail;

	entry->mad.datasize = sizeof(STL2_FREQUENT_COUNTERS_REQ);
	// fill in rest of entry->mad.data as needed
	p = (STL2_FREQUENT_COUNTERS_REQ *)entry->mad.data;
	memcpy(p->PortSelectMask, disppacket->PortSelectMask, STL_PORT_SELECTMASK_SIZE);

	p->VLSelectMask = disppacket->VLSelectMask;

	p->res.s.LocalLinkIntegrityResolution = StlResolutionToShift(pm_config.resolution.LocalLinkIntegrity, RES_ADDER_LLI);
	p->res.s.LinkErrorRecoveryResolution = StlResolutionToShift(pm_config.resolution.LinkErrorRecovery, RES_ADDER_LER);

	IB_LOG_DEBUG1_FMT(__func__, "%.*s Guid "FMT_U64" LID 0x%x PortSelectMask[3]: "FMT_U64" ",
		(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString,
		pmnodep->NodeGUID, entry->mad.addrInfo.dlid, p->PortSelectMask[3]);

	BSWAP_STL2_FREQUENT_COUNTERS_REQ(p);

	cs_cntxt_set_callback(entry, DispatchPacketCallback, disppacket);
	if (VSTATUS_OK ==  PmDispatcherSend(pm, entry))
		return VSTATUS_OK;
fail:
	PmFailPacketQuery(entry, disppacket, MMTHD_GET, STL_PM_ATTRIB_ID_FREQUENT_COUNTERS);
	return VSTATUS_NOT_FOUND;   // no work started

}   // End of PmSendGetFrequentCounters()

// on success a Get(InfrequentCounters) has been sent and Dispatcher.cntx is
// ready to process the response
// On failure, no request nor context entry is outstanding.
static Status_t PmSendGetInfrequentCounters(Pm_t *pm, PmDispatcherNode_t *dispnode, PmDispatcherPacket_t *disppacket)
{
	cntxt_entry_t *entry;
	PmNode_t *pmnodep = dispnode->info.pmnodep;
	STL_LID dlid = PmPacketDlid(disppacket);
	STL2_INFREQUENT_COUNTERS_REQ *p;

	INCREMENT_PM_COUNTER(pmCounterGetInfrequentCounters);
	entry = PmInitMad(pm, pmnodep, dlid, MMTHD_GET, STL_PM_ATTRIB_ID_INFREQUENT_COUNTERS, (disppacket->numPorts) << 24);
	if (! entry)
		goto fail;

	entry->mad.datasize = sizeof(STL2_INFREQUENT_COUNTERS_REQ);
	// fill in rest of entry->mad.data as needed
	p = (STL2_INFREQUENT_COUNTERS_REQ *)entry->mad.data;
	memcpy(p->PortSelectMask, disppacket->PortSelectMask, STL_PORT_SELECTMASK_SIZE);

	p->VLSelectMask = disppacket->VLSelectMask;

	IB_LOG_DEBUG1_FMT(__func__, "%.*s Guid "FMT_U64" LID 0x%x PortSelectMask[3]: "FMT_U64" VLSelectMask 0x%08x",
		(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString,
		pmnodep->NodeGUID, entry->mad.addrInfo.dlid, p->PortSelectMask[3], p->VLSelectMask);

	BSWAP_STL2_INFREQUENT_COUNTERS_REQ(p);

	cs_cntxt_set_callback(entry, DispatchPacketCallback, disppacket);
	if (VSTATUS_OK ==  PmDispatcherSend(pm, entry))
		return VSTATUS_OK;
fail:
	PmFailPacketQuery(entry, disppacket, MMTHD_GET, STL_PM_ATTRIB_ID_INFREQUENT_COUNTERS);
	return VSTATUS_NOT_FOUND;	// no work started

}	// End of PmSendGetInfrequentCounters()

static Status_t PmSendGetErrorInfo(Pm_t *pm, PmDispatcherNode_t *dispnode, PmDispatcherPacket_t *disppacket)
{
	cntxt_entry_t *entry;
	PmNode_t *pmnodep = dispnode->info.pmnodep;
	STL_LID dlid = PmPacketDlid(disppacket);
	STL_ERROR_INFO_REQ *p;

	INCREMENT_PM_COUNTER(pmCounterGetErrorInfo);
	entry = PmInitMad(pm, pmnodep, dlid, MMTHD_GET, STL_PM_ATTRIB_ID_ERROR_INFO, (disppacket->numPorts) << 24);
	if (! entry)
		goto fail;

	entry->mad.datasize = sizeof(STL_ERROR_INFO_REQ);
	// fill in rest of entry->mad.data as needed
	p = (STL_ERROR_INFO_REQ *)entry->mad.data;
	memcpy(p->PortSelectMask, disppacket->PortSelectMask, STL_PORT_SELECTMASK_SIZE);

	IB_LOG_DEBUG1_FMT(__func__, "%.*s Guid "FMT_U64" LID 0x%x PortSelectMask[3]: "FMT_U64"",
		(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString,
		pmnodep->NodeGUID, entry->mad.addrInfo.dlid, p->PortSelectMask[3]);

	BSWAP_STL_ERROR_INFO_REQ(p);

	cs_cntxt_set_callback(entry, DispatchPacketCallback, disppacket);
	if (VSTATUS_OK ==  PmDispatcherSend(pm, entry))
		return VSTATUS_OK;
fail:
	PmFailPacketQuery(entry, disppacket, MMTHD_GET, STL_PM_ATTRIB_ID_ERROR_INFO);
	return VSTATUS_NOT_FOUND;	// no work started

}	// End of PmSendGetErrorInfo()
static Status_t PmSendClearErrorInfo(Pm_t *pm, PmDispatcherNode_t *dispnode, PmDispatcherPacket_t *disppacket)
{
	cntxt_entry_t *entry;
	PmNode_t *pmnodep = dispnode->info.pmnodep;
	STL_LID dlid = PmPacketDlid(disppacket);
	STL_ERROR_INFO_REQ *p;

	INCREMENT_PM_COUNTER(pmCounterSetErrorInfo);
	entry = PmInitMad(pm, pmnodep, dlid, MMTHD_SET, STL_PM_ATTRIB_ID_ERROR_INFO, (disppacket->numPorts) << 24);
	if (! entry)
		goto fail;

	entry->mad.datasize = sizeof(STL_ERROR_INFO_REQ);
	// fill in rest of entry->mad.data as needed
	p = (STL_ERROR_INFO_REQ *)entry->mad.data;
	memcpy(p->PortSelectMask, disppacket->PortSelectMask, STL_PORT_SELECTMASK_SIZE);
	p->ErrorInfoSelectMask.AsReg32 = IB_UINT32_MAX;
	p->ErrorInfoSelectMask.s.Reserved = 0;

	IB_LOG_DEBUG1_FMT(__func__, "%.*s Guid "FMT_U64" LID 0x%x PortSelectMask[3]: "FMT_U64"",
		(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString,
		pmnodep->NodeGUID, entry->mad.addrInfo.dlid, p->PortSelectMask[3]);

	BSWAP_STL_ERROR_INFO_REQ(p);

	cs_cntxt_set_callback(entry, DispatchPacketCallback, disppacket);
	if (VSTATUS_OK ==  PmDispatcherSend(pm, entry))
		return VSTATUS_OK;
fail:
	PmFailPacketClear(entry, disppacket, MMTHD_SET, STL_PM_ATTRIB_ID_ERROR_INFO);
	return VSTATUS_NOT_FOUND;	// no work started

}	// End of PmSendGetErrorInfo()
static void DispatchPacketDone(Pm_t *pm, PmDispatcherPacket_t *disppacket)
{
	PmDispatcherNode_t *dispnode = disppacket->dispnode;

	IB_LOG_DEBUG3_FMT(__func__,"%.*s Guid "FMT_U64" LID 0x%x",
		(int)sizeof(dispnode->info.pmnodep->nodeDesc.NodeString), dispnode->info.pmnodep->nodeDesc.NodeString,
		dispnode->info.pmnodep->NodeGUID, dispnode->info.dispatchLid);

	DEBUG_ASSERT(dispnode->info.state != PM_DISP_NODE_DONE);
	// if dispport->failed,
	// 		then already incremented pm->Image[pm->SweepIndex].NoRespPorts
	dispnode->info.numOutstandingPackets--;
	//Cleanup DispPacket
	memset(disppacket->PortSelectMask, 0, sizeof(uint64)*4);
	disppacket->numPorts = 0;
	vs_pool_free(&pm_pool, (void *)disppacket->DispPorts);
	disppacket->DispPorts = NULL;
}

// -------------------------------------------------------------------------
// PM Packet Processing State Machine
// -------------------------------------------------------------------------

// cs_send_mad callback for all operations against multiple ports
static void DispatchPacketCallback(cntxt_entry_t *entry, Status_t status, void *data, Mai_t *mad)
{
	PmDispatcherPacket_t *disppacket = (PmDispatcherPacket_t *)data;
	PmDispatcherNode_t *dispnode = disppacket->dispnode;
	PmDispatcherPort_t *dispport;
	STL_CLEAR_PORT_STATUS *clearPortStatusMad;
	uint64_t sTime, eTime;

	if (g_pmDebugPerf) {
		(void)vs_time_get(&sTime);
	}

	IB_LOG_DEBUG3_FMT( __func__,"%.*s Guid "FMT_U64" LID 0x%x NodeState %u Ports %u PortSelectMask[3] "FMT_U64,
		(int)sizeof(dispnode->info.pmnodep->nodeDesc.NodeString), dispnode->info.pmnodep->nodeDesc.NodeString,
		dispnode->info.pmnodep->NodeGUID, PmPacketDlid(disppacket), dispnode->info.state,
		disppacket->numPorts, disppacket->PortSelectMask[3] );

	switch (dispnode->info.state) {
	case PM_DISP_NODE_GET_DATACOUNTERS:
		if (dispnode->info.pmnodep->nodeType == STL_NODE_FI) {
			if (status != VSTATUS_OK || mad == NULL) {
				PmFailPacketQuery(entry, disppacket, (mad ? mad->base.method : MMTHD_GET),
					(mad ? mad->base.aid : (dispnode->info.pmnodep->u.s.PmaIsNodeClocksSupported ?
							STL_PM_ATTRIB_ID_ALL_COUNTERS : STL_PM_ATTRIB_ID_PORT_STATUS) ) );
				goto nextpacket;	// PacketDone called on Fail
			} else if (mad->base.status != MAD_STATUS_SUCCESS) {
				PmMadFailPacketQuery(entry, mad, disppacket);
				goto nextpacket;	// PacketDone called on Fail
			} else {
				// process port status
				if (dispnode->info.pmnodep->u.s.PmaIsNodeClocksSupported) {
					STL2_ALL_COUNTERS_RSP *AllCountersMad = (STL2_ALL_COUNTERS_RSP *)&mad->data;
					BSWAP_STL2_ALL_COUNTERS_RSP(AllCountersMad);
					PmCopyAllCounters(AllCountersMad, disppacket);
				} else
				{
					STL_PORT_STATUS_RSP *portStatusMad = (STL_PORT_STATUS_RSP *)&mad->data;
					BSWAP_STL_PORT_STATUS_RSP(portStatusMad);
					PmCopyPortStatus(portStatusMad, disppacket);
				}
				dispport = &disppacket->DispPorts[0];
				dispport->pPortImage->u.s.gotDataCntrs = 1;
				dispport->pPortImage->u.s.gotErrorCntrs = 1;
			}
		} else if (dispnode->info.pmnodep->nodeType == STL_NODE_SW) {
			if (status != VSTATUS_OK || mad == NULL) {
				PmFailPacketQuery(entry, disppacket, (mad ? mad->base.method : MMTHD_GET),
					(mad ? mad->base.aid : (dispnode->info.pmnodep->u.s.PmaIsNodeClocksSupported ?
							STL_PM_ATTRIB_ID_FREQUENT_COUNTERS : STL_PM_ATTRIB_ID_DATA_PORT_COUNTERS) ) );

				goto nextpacket;	// PacketDone called on Fail
			} else if (mad->base.status != MAD_STATUS_SUCCESS) {
				PmMadFailPacketQuery(entry, mad, disppacket);
				goto nextpacket;	// PacketDone called on Fail
			}
			if (dispnode->info.pmnodep->u.s.PmaIsNodeClocksSupported) {
				if (mad->base.aid != STL_PM_ATTRIB_ID_FREQUENT_COUNTERS) {
					PmMadAttrWrongPacketQuery(entry, mad, disppacket);
					goto nextpacket;    // PacketDone called on Fail
				}
				STL2_FREQUENT_COUNTERS_RSP *frequentCountersMad = (STL2_FREQUENT_COUNTERS_RSP *)&mad->data;
				BSWAP_STL2_FREQUENT_COUNTERS_RSP(frequentCountersMad);

				if ((memcmp(frequentCountersMad->PortSelectMask, disppacket->PortSelectMask, sizeof(uint64)*4) != 0) ||
					(frequentCountersMad->VLSelectMask != disppacket->VLSelectMask)) {
					PmMadSelectWrongPacketQuery(entry, mad, disppacket);
					goto nextpacket;    // PacketDone called on Fail
				}
				// Process Frequent Counters MAD
				PmCopyFrequentCounters(frequentCountersMad, disppacket);
			} else
			{
				if (mad->base.aid != STL_PM_ATTRIB_ID_DATA_PORT_COUNTERS) {
					PmMadAttrWrongPacketQuery(entry, mad, disppacket);
					goto nextpacket;    // PacketDone called on Fail
				}
				STL_DATA_PORT_COUNTERS_RSP *dataPortCountersMad = (STL_DATA_PORT_COUNTERS_RSP *)&mad->data;
				BSWAP_STL_DATA_PORT_COUNTERS_RSP(dataPortCountersMad);

				if ((memcmp(dataPortCountersMad->PortSelectMask, disppacket->PortSelectMask, sizeof(uint64)*4) != 0) ||
					(dataPortCountersMad->VLSelectMask != disppacket->VLSelectMask)) {
					PmMadSelectWrongPacketQuery(entry, mad, disppacket);
					goto nextpacket;	// PacketDone called on Fail
				}
				// Process Data Port Counters MAD
				PmCopyDataPortCounters(dataPortCountersMad, disppacket);
			}
		}
		break;

	case PM_DISP_NODE_GET_ERRORCOUNTERS:
		if (status != VSTATUS_OK || mad == NULL) {

			PmFailPacketQuery(entry, disppacket, (mad ? mad->base.method : MMTHD_GET),
					(mad ? mad->base.aid : (dispnode->info.pmnodep->u.s.PmaIsNodeClocksSupported ?
							STL_PM_ATTRIB_ID_INFREQUENT_COUNTERS : STL_PM_ATTRIB_ID_ERROR_PORT_COUNTERS) ) );

			goto nextpacket;	// PacketDone called on Fail
		} else if (mad->base.status != MAD_STATUS_SUCCESS) {
			PmMadFailPacketQuery(entry, mad, disppacket);
			goto nextpacket;	// PacketDone called on Fail
		}

		if (dispnode->info.pmnodep->u.s.PmaIsNodeClocksSupported) {
			if (mad->base.aid != STL_PM_ATTRIB_ID_INFREQUENT_COUNTERS) {
				PmMadAttrWrongPacketQuery(entry, mad, disppacket);
				goto nextpacket;	// PacketDone called on Fail
			}

			STL2_INFREQUENT_COUNTERS_RSP *infrequentCountersMad = (STL2_INFREQUENT_COUNTERS_RSP *)&mad->data;
			BSWAP_STL2_INFREQUENT_COUNTERS_RSP(infrequentCountersMad);

			if ((memcmp(infrequentCountersMad->PortSelectMask, disppacket->PortSelectMask, sizeof(uint64)*4) != 0) ||
				(infrequentCountersMad->VLSelectMask != disppacket->VLSelectMask)) {
				PmMadSelectWrongPacketQuery(entry, mad, disppacket);
				goto nextpacket;    // PacketDone called on Fail
			}
			// Process Infrequent Counters MAD
			PmCopyInfrequentCounters(infrequentCountersMad, disppacket);
		} else 
		{
			if (mad->base.aid != STL_PM_ATTRIB_ID_ERROR_PORT_COUNTERS) {
				PmMadAttrWrongPacketQuery(entry, mad, disppacket);
				goto nextpacket;	// PacketDone called on Fail
			}

			STL_ERROR_PORT_COUNTERS_RSP *errorPortCountersMad = (STL_ERROR_PORT_COUNTERS_RSP *)&mad->data;
			BSWAP_STL_ERROR_PORT_COUNTERS_RSP(errorPortCountersMad);

			if ((memcmp(errorPortCountersMad->PortSelectMask, disppacket->PortSelectMask, sizeof(uint64)*4) != 0) ||
				(errorPortCountersMad->VLSelectMask != disppacket->VLSelectMask)) {
				PmMadSelectWrongPacketQuery(entry, mad, disppacket);
				goto nextpacket;	// PacketDone called on Fail
			}
			// process error port counters
			PmCopyErrorPortCounters(errorPortCountersMad, disppacket);
		}
		break;

	case PM_DISP_NODE_CLR_PORT_STATUS:
		// we only get here if we successfully got counters
		// we already tabulated, so on failure we simply do not set the Clear
		// flags in the pCounters.  Hence next sweep will assume we didn't clear
		//DEBUG_ASSERT(dispport->pCounters->flags & PM_PORT_GOT_COUNTERS);
		if (status != VSTATUS_OK || mad == NULL) {
			PmFailPacketClear(entry, disppacket, (mad ? mad->base.method : MMTHD_SET),
					(mad ? mad->base.aid : STL_PM_ATTRIB_ID_CLEAR_PORT_STATUS) );
			goto nextpacket;
#if 0
		} else if (mad->base.status != MAD_STATUS_SUCCESS) {
			PmMadFailPacketClear(entry, mad, disppacket);
			goto nextpacket;	// PacketDone called on Fail
		} else if (mad->base.aid != PM_ATTRIB_ID_PORT_COUNTERS) {
			PmMadAttrWrongPacketClear(entry, mad, disppacket);
			goto nextpacket;	// PacketDone called on Fail
#endif
		} else {
			dispport = &disppacket->DispPorts[0];
			uint32 select = dispport->pPortImage->clearSelectMask.AsReg32;
			clearPortStatusMad = (STL_CLEAR_PORT_STATUS *)&mad->data;
			BSWAP_STL_CLEAR_PORT_STATUS_REQ(clearPortStatusMad);
			if ((memcmp(clearPortStatusMad->PortSelectMask, disppacket->PortSelectMask, sizeof(uint64)*4) != 0) ||
				(clearPortStatusMad->CounterSelectMask.AsReg32 != select)) {
				PmFailPacketClear(entry, disppacket, (mad ? mad->base.method : 0), (mad ? mad->base.aid : 0));
				goto nextpacket;
			}
			// process clear port counters
			//PmClearSelectedPortCounters(dispnode->pm, disppacket);
		}
		break;
	case PM_DISP_NODE_GET_ERRORINFO:
		if (status != VSTATUS_OK || mad == NULL) {
			PmFailPacketQuery(entry, disppacket, (mad ? mad->base.method : MMTHD_GET),
				(mad ? mad->base.aid : STL_PM_ATTRIB_ID_ERROR_INFO));
			goto nextpacket;
		} else if (mad->base.status != MAD_STATUS_SUCCESS) {
			PmMadFailPacketQuery(entry, mad, disppacket);
			goto nextpacket;	// PacketDone called on Fail
		} else if (mad->base.aid != STL_PM_ATTRIB_ID_ERROR_INFO) {
			PmMadAttrWrongPacketQuery(entry, mad, disppacket);
			goto nextpacket;	// PacketDone called on Fail
		} else {
			STL_ERROR_INFO_RSP *errorInfoMad = (STL_ERROR_INFO_RSP *)&mad->data;
			BSWAP_STL_ERROR_INFO_RSP(errorInfoMad);

			PmCopyErrorInfo(errorInfoMad, disppacket);
		}
		break;
	case PM_DISP_NODE_CLR_ERRORINFO:
		if (status != VSTATUS_OK || mad == NULL) {
			PmFailPacketClear(entry, disppacket, (mad ? mad->base.method : MMTHD_SET),
					(mad ? mad->base.aid : STL_PM_ATTRIB_ID_ERROR_INFO) );
			goto nextpacket;
#if 0
		} else if (mad->base.status != MAD_STATUS_SUCCESS) {
			PmMadFailPacketClear(entry, mad, disppacket);
			goto nextpacket;	// PacketDone called on Fail
		} else if (mad->base.aid != STL_PM_ATTRIB_ID_ERROR_INFO) {
			PmMadAttrWrongPacketClear(entry, mad, disppacket);
			goto nextpacket;	// PacketDone called on Fail
#endif
		} else {
			dispport = &disppacket->DispPorts[0];
			STL_ERROR_INFO_REQ *clearErrorInfoMad = (STL_ERROR_INFO_REQ *)&mad->data;
			BSWAP_STL_ERROR_INFO_REQ(clearErrorInfoMad);
			if (memcmp(clearErrorInfoMad->PortSelectMask, disppacket->PortSelectMask, sizeof(uint64)*4) != 0) {
				PmFailPacketClear(entry, disppacket, (mad ? mad->base.method : 0), (mad ? mad->base.aid : 0));
				goto nextpacket;
			}
		}
		break;
	default:
		ASSERT(0);	// or log error
	}    // End of switch (dispnode->info.state)

	if (g_pmDebugPerf) {
		PmDispatcherPerfCalcPost(dispnode->pm, mad, entry, dispnode->info.pmnodep);
	}
	cs_cntxt_retire_nolock( entry, &dispnode->pm->Dispatcher.cntx  );

	DispatchPacketDone(dispnode->pm, disppacket);

nextpacket:

	if (VSTATUS_OK == DispatchNextPacket(dispnode->pm, dispnode, disppacket))
		goto done;

	if (dispnode->info.numOutstandingPackets)
		goto done;

	// all Ports Done
	if (VSTATUS_OK == DispatchNodeNextStep(dispnode->pm, dispnode->info.pmnodep, dispnode))
		goto done;

	// if NodeNextStep returns ! OK, then Node will be done
	DEBUG_ASSERT(dispnode->info.state == PM_DISP_NODE_DONE);

	// loops til finds a node or none left, wake main thread if all done
	(void)DispatchNextNode(dispnode->pm, dispnode);
done:
	if (g_pmDebugPerf) {
		(void)vs_time_get(&eTime);
		dispnode->pm->Dispatcher.perf_stats.callback_calc_time += (eTime - sTime);
	}

}	// End of DispatchPacketCallback()

// -------------------------------------------------------------------------
// PM Node Processing State Machine
// -------------------------------------------------------------------------

extern Pm_t g_pmSweepData;
// Compare function used by qsort() to sort active ports for data counters
// return n < 0 for a < b   
//        n = 0 for a == b  
//        n > 0 for a > b   
int PmDispatcherSwitchPortDataCompare(const void *a, const void *b)
{
	// First Level Compare: NULL check -> Descending 
	PmDispatcherSwitchPort_t *A = (PmDispatcherSwitchPort_t *)a;
	PmDispatcherSwitchPort_t *B = (PmDispatcherSwitchPort_t *)b;
    
	if (A->flags.s.Skip && B->flags.s.Skip)		return 0;
	if (A->flags.s.Skip)						return 1;
	if (B->flags.s.Skip)						return -1;
	if (g_pmSweepData.pmFlags & STL_PM_PROCESS_VL_COUNTERS) {
		// Second Level Compare: numVLs -> Descending
		if (A->NumVLs < B->NumVLs) return 1;
		if (A->NumVLs > B->NumVLs) return -1;

		// Third Level Compare: VLSelectMask -> Ascending
		if (A->VLSelectMask < B->VLSelectMask) return -1;
		if (A->VLSelectMask > B->VLSelectMask) return 1;
	}
	return 0;
}	// End of PmDispatcherSwitchPortDataCompare()

// Compare function used by qsort() to sort active ports for error counters
// return n < 0 for a < b   
//        n = 0 for a == b  
//        n > 0 for a > b   
int PmDispatcherSwitchPortErrorCompare(const void *a, const void *b)
{
	// First Level Compare: NULL check -> Descending 
	PmDispatcherSwitchPort_t *A = (PmDispatcherSwitchPort_t *)a;
	PmDispatcherSwitchPort_t *B = (PmDispatcherSwitchPort_t *)b;
    
	if (A->flags.s.Skip && B->flags.s.Skip)					return 0;
	if (A->flags.s.Skip)									return 1;
	if (B->flags.s.Skip)									return -1;
	if (A->flags.s.NeedsError && B->flags.s.NeedsError)		return 0;
    if (A->flags.s.NeedsError)							return -1;
    if (B->flags.s.NeedsError)							return 1;
	if (g_pmSweepData.pmFlags & STL_PM_PROCESS_VL_COUNTERS) {
        // Second Level Compare: numVLs -> Descending
        if (A->NumVLs < B->NumVLs) return 1;
        if (A->NumVLs > B->NumVLs) return -1;

		// Third Level Compare: VLSelectMask -> Ascending
        if (A->VLSelectMask < B->VLSelectMask) return -1;
        if (A->VLSelectMask > B->VLSelectMask) return 1;
    }
    return 0;
}	// End of PmDispatcherSwitchPortErrorCompare()

// Compare function used by qsort() to sort active ports for clear counters
// return n < 0 for a < b   
//        n = 0 for a == b  
//        n > 0 for a > b   
int PmDispatcherSwitchPortClearCompare(const void *a, const void *b)
{
	// First Level Compare: NULL check -> Descending 
	PmDispatcherSwitchPort_t *A = (PmDispatcherSwitchPort_t *)a;
	PmDispatcherSwitchPort_t *B = (PmDispatcherSwitchPort_t *)b;
    
	if (A->flags.s.Skip && B->flags.s.Skip)					return 0;
	if (A->flags.s.Skip)									return 1;
	if (B->flags.s.Skip)                                  return -1;
	if (A->flags.s.NeedsClear && B->flags.s.NeedsClear)		return 0;
    if (A->flags.s.NeedsClear)							return -1;
    if (B->flags.s.NeedsClear)							return 1;

    return 0;
}	// End of PmDispatcherSwitchPortClearCompare()
int PmDispatcherSwitchPortErrorInfoCompare(const void *a, const void *b)
{
	// First Level Compare: NULL check -> Descending
	PmDispatcherSwitchPort_t *A = (PmDispatcherSwitchPort_t *)a;
	PmDispatcherSwitchPort_t *B = (PmDispatcherSwitchPort_t *)b;

	if (A->flags.s.Skip && B->flags.s.Skip)                     return 0;
	if (A->flags.s.Skip)                                        return 1;
	if (B->flags.s.Skip)                                        return -1;
	if (A->flags.s.NeedsErrorInfo && B->flags.s.NeedsErrorInfo) return 0;
	if (A->flags.s.NeedsErrorInfo)                              return -1;
	if (B->flags.s.NeedsErrorInfo)                              return 1;

    return 0;
}	// End of PmDispatcherSwitchPortErrorInfoCompare()
int PmDispatcherSwitchPortErrorInfoClearCompare(const void *a, const void *b)
{
	// First Level Compare: NULL check -> Descending
	PmDispatcherSwitchPort_t *A = (PmDispatcherSwitchPort_t *)a;
	PmDispatcherSwitchPort_t *B = (PmDispatcherSwitchPort_t *)b;

	if (A->flags.s.Skip && B->flags.s.Skip)                           return 0;
	if (A->flags.s.Skip)                                              return 1;
	if (B->flags.s.Skip)                                              return -1;
	if (A->flags.s.NeedsClearErrorInfo && B->flags.s.NeedsClearErrorInfo) return 0;
	if (A->flags.s.NeedsClearErrorInfo)                               return -1;
	if (B->flags.s.NeedsClearErrorInfo)                               return 1;

    return 0;
}	// End of PmDispatcherSwitchPortErrorInfoClearCompare()

// Compare function used by qsort() to sort DispPorts array in disppacket struct
// return n < 0 for a < b
//        n = 0 for a == b
//        n > 0 for a > b
int PmDispatcherPortNumCompare(const void *a, const void *b)
{
	// First Level Compare: NULL check -> Descending
	PmDispatcherPort_t *A = (PmDispatcherPort_t *)a;
	PmDispatcherPort_t *B = (PmDispatcherPort_t *)b;

	return (A->pmportp->portNum - B->pmportp->portNum);
}	// End of PmDispatcherPortNumCompare()

// start processing of a node
// returns OK if a node was dispatched, returns NOT_FOUND if none dispatched
static Status_t DispatchNode(Pm_t *pm, PmNode_t *pmnodep, STL_LID lid, PmDispatcherNode_t *dispnode)
{
	IB_LOG_DEBUG3_FMT(__func__,"%.*s Guid "FMT_U64" LID 0x%x",
		(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString,
		pmnodep->NodeGUID, lid);

	memset(&dispnode->info, 0, sizeof(dispnode->info));
	dispnode->info.pmnodep = pmnodep;
	// Keep the per-dispatch LID out of shared PmNode state.
	dispnode->info.dispatchLid = lid;
	dispnode->info.numPorts = pmnodep->numPorts + 1;
	pm->Dispatcher.numOutstandingNodes++;
	return DispatchNodeNextStep(pm, pmnodep, dispnode);
}

// Continue processing of a node, use when 1st start processing and on
// callbacks to advance to next state/operation on the node
// return:
// 	OK - next packet inflight
// 	VSTATUS_NOT_FOUND - no more work needed/possible, NodeDone called
static Status_t DispatchNodeNextStep(Pm_t *pm, PmNode_t *pmnodep, PmDispatcherNode_t *dispnode)
{
	uint8 ret;
	int i, j;
	size_t size;
	Status_t status;
    uint32 VlSelectMask;
	uint32 clearCounterSelect;
	PmPort_t *pmportp;

	IB_LOG_DEBUG3_FMT(__func__,"%.*s Guid "FMT_U64" LID 0x%x NodeState %u",
		(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString,
		pmnodep->NodeGUID, dispnode->info.dispatchLid, dispnode->info.state);

	switch (dispnode->info.state) {
	case PM_DISP_NODE_NONE:
		if (! pmnodep->u.s.PmaGotClassPortInfo) {
			// Send only one ClassPortInfo request for a multi-port HFI.
			if (pm_is_multi_port_ca(pmnodep))
				pmnodep->u.s.PmaGotClassPortInfo = 1;

			dispnode->info.state = PM_DISP_NODE_CLASS_INFO;
			return PmSendGetClassPortInfo(pm, dispnode);
		}
	case PM_DISP_NODE_CLASS_INFO:
		dispnode->info.state = PM_DISP_NODE_GET_DATACOUNTERS;
        // Allocate activePorts[]
		size = sizeof(PmDispatcherSwitchPort_t) * (dispnode->info.numPorts + 1);

        status = vs_pool_alloc(&pm_pool, size, (void *)&dispnode->info.activePorts);
        if (status != VSTATUS_OK || !dispnode->info.activePorts) {
            IB_LOG_ERROR_FMT(__func__, "PM: Failed to allocate Dispatcher activePorts for Node:%.*s status:%u",
                (int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString, status);
            return VSTATUS_NOT_FOUND;
        }
        memset(dispnode->info.activePorts, 0, size);

		// Initialize activePorts[] for DataPortCounters of the switch
		if (pmnodep->nodeType == STL_NODE_SW) {
			for (i = 0; i <= dispnode->info.numPorts; i++) {

				pmportp = pmnodep->up.swPorts[i];

				if ( !(pmportp) || !(pmportp->Image[pm->SweepIndex].u.s.active) /* || !(pmportp->u.s.PmaAvoid) */) {
					
					dispnode->info.activePorts[i].portNum = 0xFF;
					dispnode->info.activePorts[i].flags.s.Skip = 1;
					continue;
				}
				dispnode->info.activePorts[i].portNum = pmportp->portNum;
				dispnode->info.activePorts[i].flags.AsReg8 = 0;

				if (pm->pmFlags & STL_PM_PROCESS_VL_COUNTERS) {
					dispnode->info.activePorts[i].VLSelectMask = pmportp->Image[pm->SweepIndex].vlSelectMask;
					for ( j = 0, VlSelectMask = dispnode->info.activePorts[i].VLSelectMask;
							j < STL_MAX_VLS; j++, VlSelectMask >>= 1 ) 
						if (VlSelectMask & 0x1)
							dispnode->info.activePorts[i].NumVLs++;
				}
			}
		} else {
			// Initialize activePorts[] for DataPortCounters of the CA
			for (i = 0; i <= dispnode->info.numPorts; i++) {

				pmportp = pmnodep->up.caPorts[i];

				if ( !(pmportp) || !(pmportp->Image[pm->SweepIndex].u.s.active) /* || !(pmportp->u.s.PmaAvoid) */) {
					
					dispnode->info.activePorts[i].portNum = 0xFF;
					dispnode->info.activePorts[i].flags.s.Skip = 1;
					continue;
				}
				dispnode->info.activePorts[i].portNum = pmportp->portNum;
				dispnode->info.activePorts[i].flags.AsReg8 = 0;

				if (pm->pmFlags & STL_PM_PROCESS_VL_COUNTERS) {
					dispnode->info.activePorts[i].VLSelectMask = pmportp->Image[pm->SweepIndex].vlSelectMask;
					for ( j = 0, VlSelectMask = dispnode->info.activePorts[i].VLSelectMask;
							j < STL_MAX_VLS; j++, VlSelectMask >>= 1 ) 
						if (VlSelectMask & 0x1)
							dispnode->info.activePorts[i].NumVLs++;
				}
			}
		}

		dispnode->info.nextPort = dispnode->info.activePorts;
        
		// Sort activePorts[], ordering by number of VLs and VLSelectMask;
		//  shift non-active ports to the end
		if (dispnode->info.numPorts > 1) {
			qsort( dispnode->info.activePorts, (size_t)dispnode->info.numPorts,
				sizeof(PmDispatcherSwitchPort_t), PmDispatcherSwitchPortDataCompare );
		}

		for (i = 0; i <= dispnode->info.numPorts; i++) {
			IB_LOG_DEBUG4_FMT( __func__,"%.*s Post-qsort: activePorts[%d]: numVLs %u portNum %u flags 0x%02x VLSelect 0x%08x",
				(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString, i,
				dispnode->info.activePorts[i].NumVLs, dispnode->info.activePorts[i].portNum, 
				dispnode->info.activePorts[i].flags.AsReg8, dispnode->info.activePorts[i].VLSelectMask);
		}
        
		ret = DispatcherStartSweepAllPorts(pm, dispnode);

		if (ret)
			return VSTATUS_OK;
		// fallthrough, no ports with packets inflight

	case PM_DISP_NODE_GET_DATACOUNTERS:

		if (pmnodep->nodeType == STL_NODE_SW) {
			if (dispnode->info.u.s.needError) {
				dispnode->info.state = PM_DISP_NODE_GET_ERRORCOUNTERS;
				// Initialize activePorts[] for ErrorPortCounters
				if (!dispnode->info.activePorts) {
					IB_LOG_ERROR_FMT(__func__, "PM: No Dispatcher activePorts for Node: %.*s",
						(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString);
					return VSTATUS_NOT_FOUND;
				}
				// Sort activePorts[], ordering by number of VLs and VLSelectMask;
				//  shift non-active ports and ports not needing error counters query to the end
				if (dispnode->info.numPorts > 1) {
					qsort( dispnode->info.activePorts, (size_t)dispnode->info.numPorts,
						   sizeof(PmDispatcherSwitchPort_t), PmDispatcherSwitchPortErrorCompare );
				}
				for (i = 0; i <= dispnode->info.numPorts && dispnode->info.activePorts[i].flags.s.NeedsError; i++) {
					dispnode->info.activePorts[i].flags.s.IsDispatched = 0;
				}
				ret = DispatcherStartSweepAllPorts(pm, dispnode);

				if (ret)
					return VSTATUS_OK;
			}
		}
		// fallthrough, no ports with packets inflight
		
	case PM_DISP_NODE_GET_ERRORCOUNTERS:
		// Tabulate ports and collect information on needed clears
		dispnode->info.u.s.needClearSome = 0;
		dispnode->info.u.s.canClearAll = 1;
		dispnode->info.clearCounterSelect = clearCounterSelect = 0;
		for (i = 0; i <= dispnode->info.numPorts && !dispnode->info.activePorts[i].flags.s.Skip; i++) {
			if (pmnodep->nodeType == STL_NODE_SW) {
				pmportp = pmnodep->up.swPorts[dispnode->info.activePorts[i].portNum];
			} else {
				pmportp = pmnodep->up.caPorts[dispnode->info.activePorts[i].portNum];
			}
			
			if (PmTabulatePort(pm, pmportp, pm->SweepIndex, &clearCounterSelect)) {
				if (dispnode->info.clearCounterSelect && (clearCounterSelect != dispnode->info.clearCounterSelect))
					dispnode->info.u.s.canClearAll = 0;

				dispnode->info.activePorts[i].flags.s.NeedsClear = 1;
				dispnode->info.u.s.needClearSome = 1;
			}
		}

		if (dispnode->info.u.s.needClearSome) {
			dispnode->info.state = PM_DISP_NODE_CLR_PORT_STATUS;
			// Initialize activePorts[] for ClearPortCounters
			if (!dispnode->info.activePorts) {
				IB_LOG_ERROR_FMT(__func__, "PM: No Dispatcher activePorts for Node: %.*s",
					(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString);
				return VSTATUS_NOT_FOUND;
			}
			// Sort activePorts[]
			//  shift non-active ports and ports not needing clear to the end
			if (dispnode->info.numPorts > 1) {
				qsort( dispnode->info.activePorts, (size_t)dispnode->info.numPorts,
					   sizeof(PmDispatcherSwitchPort_t), PmDispatcherSwitchPortClearCompare );
			}
			for (i = 0; i <= dispnode->info.numPorts && dispnode->info.activePorts[i].flags.s.NeedsClear; i++) {
				dispnode->info.activePorts[i].flags.s.IsDispatched = 0;
			}
			ret = DispatcherStartSweepAllPorts(pm, dispnode);
				
			if (ret)
				return VSTATUS_OK;
		}
		// fallthrough, no ports with packets inflight
	case PM_DISP_NODE_CLR_PORT_STATUS:
		if (dispnode->info.u.s.needErrorInfo) {
			dispnode->info.state = PM_DISP_NODE_GET_ERRORINFO;
			if (!dispnode->info.activePorts) {
				IB_LOG_ERROR_FMT(__func__, "PM: No Dispatcher activePorts for Node: %.*s",
					(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString);
				return VSTATUS_NOT_FOUND;
			}
			// Sort activePorts[]
			//  shift non-active ports and ports not needing clear to the end
			if (dispnode->info.numPorts > 1) {
				qsort( dispnode->info.activePorts, (size_t)dispnode->info.numPorts,
					   sizeof(PmDispatcherSwitchPort_t), PmDispatcherSwitchPortErrorInfoCompare );
			}
			for (i = 0; i <= dispnode->info.numPorts && dispnode->info.activePorts[i].flags.s.NeedsErrorInfo; i++) {
				dispnode->info.activePorts[i].flags.s.IsDispatched = 0;
			}
			ret = DispatcherStartSweepAllPorts(pm, dispnode);

			if (ret)
				return VSTATUS_OK;
		}
		// fallthrough, no ports with packets inflight

	case PM_DISP_NODE_GET_ERRORINFO:
		if (dispnode->info.u.s.needClearErrorInfo) {
			dispnode->info.state = PM_DISP_NODE_CLR_ERRORINFO;
			if (!dispnode->info.activePorts) {
				IB_LOG_ERROR_FMT(__func__, "PM: No Dispatcher activePorts for Node: %.*s",
					(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString);
				return VSTATUS_NOT_FOUND;
			}
			// Sort activePorts[]
			//  shift non-active ports and ports not needing clear to the end
			if (dispnode->info.numPorts > 1) {
				qsort( dispnode->info.activePorts, (size_t)dispnode->info.numPorts,
					   sizeof(PmDispatcherSwitchPort_t), PmDispatcherSwitchPortErrorInfoClearCompare );
			}
			for (i = 0; i <= dispnode->info.numPorts && dispnode->info.activePorts[i].flags.s.NeedsClearErrorInfo; i++) {
				dispnode->info.activePorts[i].flags.s.IsDispatched = 0;
			}
			ret = DispatcherStartSweepAllPorts(pm, dispnode);

			if (ret)
				return VSTATUS_OK;
		}
		// fallthrough, no ports with packets inflight

	case PM_DISP_NODE_CLR_ERRORINFO:
		DispatchNodeDone(pm, dispnode);
		return VSTATUS_NOT_FOUND;

	case PM_DISP_NODE_DONE:
		DEBUG_ASSERT(0);	// unexpected state
		return VSTATUS_NOT_FOUND;	// nothing else to do for this node

	default:
		DEBUG_ASSERT(0);	// unexpected state
		DispatchNodeDone(pm, dispnode);
		return VSTATUS_NOT_FOUND;
	}

}	// End of DispatchNodeNextStep()

// returns number of ports with packets in flight
// if 0 then caller need not wait, no packets in flight
static uint8 DispatcherStartSweepAllPorts(Pm_t *pm, PmDispatcherNode_t *dispnode)
{
	uint8 slot;
	Status_t status;
#ifndef VIEO_TRACE_DISABLED
	PmNode_t *pmnodep = dispnode->info.pmnodep;

	IB_LOG_DEBUG3_FMT(__func__,"%.*s Guid "FMT_U64" LID 0x%x NodeState %u",
		(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString,
		pmnodep->NodeGUID, dispnode->info.dispatchLid, dispnode->info.state);
#endif

    for (slot = 0; slot < pm_config.PmaBatchSize; ) {
	// reset numVLs back to 0 in case it has changed since the last PM sweep
	dispnode->DispPackets[slot].numVLs = 0;
        status = DispatchNextPacket(pm, dispnode, &dispnode->DispPackets[slot]);
		switch (status) {
		case VSTATUS_OK:
            slot++;
			continue;
		case VSTATUS_NOPORT:
			return slot;
		case VSTATUS_NOT_FOUND:
			break;
		default:
			IB_LOG_ERROR_FMT(__func__, "PM: Unknown Return Status (%u) from DispatchNextPacket() Node:%.*s", status,
				(int)sizeof(dispnode->info.pmnodep->nodeDesc.NodeString), dispnode->info.pmnodep->nodeDesc.NodeString);
		}
    }

	return slot;

}	// End of DispatcherStartSweepAllPorts()

// returns OK if a packet was dispatched, returns NOT_FOUND if none dispatched
static Status_t DispatchNextPacket(Pm_t *pm, PmDispatcherNode_t *dispnode, PmDispatcherPacket_t *disppacket)
{
	PmNode_t *pmnodep = dispnode->info.pmnodep;
    PmPort_t *pmportp;

	if (pm_shutdown || g_pmEngineState != PM_ENGINE_STARTED) {
		IB_LOG_INFO0("PM Engine shut down requested");
		dispnode->info.u.s.needClearSome = FALSE;
		goto abort;
	}
      
	IB_LOG_DEBUG3_FMT(__func__,"%.*s Guid "FMT_U64" LID 0x%x Node State %u",
		(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString,
		pmnodep->NodeGUID, dispnode->info.dispatchLid, dispnode->info.state);

	dispnode->info.nextPort = dispnode->info.activePorts; //reset pointer to the top to grab and skipped over ports

	while ( dispnode->info.nextPort->flags.s.Skip != 1 ) {
		if (pmnodep->nodeType == STL_NODE_SW)
			pmportp = pmnodep->up.swPorts[dispnode->info.nextPort->portNum];
		else
			pmportp = pmnodep->up.caPorts[dispnode->info.nextPort->portNum];

		//FIXME: ACG - Should this be added to parent function like above and removed?
		// Commented out because it will cause Inf loop when true.
		// I am not removing this code, because It may be useful when multiport queries fail.
		//if (pmportp->Image[pm->SweepIndex].u.s.queryStatus != PM_QUERY_STATUS_OK) 
		//	continue;
        
		switch(MergePortIntoPacket(pm, dispnode, pmportp, disppacket))
        {
		case PM_DISP_SW_MERGE_NOMERGE:
			if (disppacket->numPorts == 0) {
				if (dispnode->info.nextPort != &dispnode->info.activePorts[dispnode->info.numPorts-1]) {
					dispnode->info.nextPort++;
					continue;
				}
				else goto doneNode;

			}
        case PM_DISP_SW_MERGE_CONTINUE:
			if (dispnode->info.nextPort != &dispnode->info.activePorts[dispnode->info.numPorts-1]) {
				dispnode->info.nextPort++;
				continue;
			}
		case PM_DISP_SW_MERGE_DONE:
			if (VSTATUS_OK == DispatchPacketNextStep(pm, dispnode, disppacket))
                return VSTATUS_OK;
            goto abort; 
        case PM_DISP_SW_MERGE_ERROR:
				IB_LOG_ERROR_FMT( __func__,"PM: MergePortIntoPacket() Failure" );
            goto abort;   
        default:
            goto abort;
        }
	} // End of While()
	
	if (disppacket->numPorts) {
		if (VSTATUS_OK == DispatchPacketNextStep(pm, dispnode, disppacket))
                return VSTATUS_OK;
	}
doneNode:
	return VSTATUS_NOPORT;
abort:
	if (disppacket->DispPorts) {
		vs_pool_free(&pm_pool, disppacket->DispPorts);
		disppacket->DispPorts = NULL;
	}
	return VSTATUS_NOT_FOUND;
}
int MergePortIntoPacket(Pm_t *pm, PmDispatcherNode_t *dispnode, PmPort_t *pmportp, PmDispatcherPacket_t *disppacket)
{
                           // TOTAL - (SM LID-Routed packet header + Mkey) = PM PAYLOAD = 2024
    size_t sizeRemaining = STL_MAX_PAYLOAD_SMP_LR + sizeof(uint64); 
    size_t sizePortInMad;
	Status_t status;
	PmPort_t *pmFirstPort;

	IB_LOG_DEBUG3_FMT(__func__,"%.*s Guid "FMT_U64" LID 0x%x Node State %u PortSelectMask[3] "FMT_U64" ",
		(int)sizeof(dispnode->info.pmnodep->nodeDesc.NodeString), dispnode->info.pmnodep->nodeDesc.NodeString,
		dispnode->info.pmnodep->NodeGUID, dispnode->info.dispatchLid,
		dispnode->info.state, disppacket->PortSelectMask[3]);

    switch (dispnode->info.state) {
	case PM_DISP_NODE_GET_DATACOUNTERS:
		if (dispnode->info.pmnodep->nodeType == STL_NODE_SW) {
			if (dispnode->info.pmnodep->u.s.PmaIsNodeClocksSupported) {
				sizeRemaining -= (sizeof(STL2_FREQUENT_COUNTERS_RSP) - sizeof(STL2_FREQUENT_COUNTERS_PORT));
			} else 
			{
				sizeRemaining -= (sizeof(STL_DATA_PORT_COUNTERS_RSP) - sizeof(struct _port_dpctrs));
			}
		}
        break;
	case PM_DISP_NODE_GET_ERRORCOUNTERS:
		if (dispnode->info.pmnodep->u.s.PmaIsNodeClocksSupported) {
			sizeRemaining -= (sizeof(STL2_INFREQUENT_COUNTERS_RSP) - sizeof(STL2_INFREQUENT_COUNTERS_PORT));
		} else 
		{
			sizeRemaining -= (sizeof(STL_ERROR_PORT_COUNTERS_RSP) - sizeof(struct _port_epctrs));
		}
        break;
	case PM_DISP_NODE_CLR_PORT_STATUS:
		sizeRemaining -= sizeof(STL_CLEAR_PORT_STATUS);
        break;
	case PM_DISP_NODE_GET_ERRORINFO:
		sizeRemaining -= (sizeof(STL_ERROR_INFO_RSP) - sizeof(struct _port_error_info));
        break;
	case PM_DISP_NODE_CLR_ERRORINFO:
		sizeRemaining -= sizeof(STL_ERROR_INFO_RSP);
        break;
	default:
        //LOG ERROR 
        return PM_DISP_SW_MERGE_ERROR;
    }

    sizePortInMad = CalculatePortInPacket(dispnode, disppacket);
    if(sizePortInMad == (size_t)(-1)) 
        return PM_DISP_SW_MERGE_ERROR;  
    
	if (disppacket->numPorts == 0) {
		switch (dispnode->info.state) {
		case PM_DISP_NODE_GET_DATACOUNTERS:
			if (dispnode->info.pmnodep->nodeType == STL_NODE_SW) {
				status = vs_pool_alloc(&pm_pool, sizeof(PmDispatcherPort_t) * (sizeRemaining/sizePortInMad), (void *)&disppacket->DispPorts);
			} else {
				status = vs_pool_alloc(&pm_pool, sizeof(PmDispatcherPort_t), (void *)&disppacket->DispPorts);
			}
			break;
		case PM_DISP_NODE_GET_ERRORCOUNTERS:
			status = vs_pool_alloc(&pm_pool, sizeof(PmDispatcherPort_t) * (sizeRemaining/sizePortInMad), (void *)&disppacket->DispPorts);
			break;
		case PM_DISP_NODE_CLR_PORT_STATUS:
			status = vs_pool_alloc(&pm_pool, sizeof(PmDispatcherPort_t), (void *)&disppacket->DispPorts);
			break;
		case PM_DISP_NODE_GET_ERRORINFO:
			status = vs_pool_alloc(&pm_pool, sizeof(PmDispatcherPort_t) * (sizeRemaining/sizePortInMad), (void *)&disppacket->DispPorts);
			break;
		case PM_DISP_NODE_CLR_ERRORINFO:
			status = vs_pool_alloc(&pm_pool, sizeof(PmDispatcherPort_t), (void *)&disppacket->DispPorts);
			break;
		default:
			return PM_DISP_SW_MERGE_ERROR;
		}
		if (status != VSTATUS_OK) {
			return PM_DISP_SW_MERGE_ERROR;
		}
	}
    sizeRemaining -= sizePortInMad * disppacket->numPorts;
    
    // Check if packet is complete;
    if (sizeRemaining > sizePortInMad) {                                                
        // Check if port was already dispatched
        if (dispnode->info.nextPort->flags.s.IsDispatched)
			goto nomerge;
        //-Check if port is marked as DoNotMerge
        if (dispnode->info.nextPort->flags.s.DoNotMerge) {                          
            //--if Packet is not empty skip this port.  
            disppacket->DispPorts[0].pmportp = pmportp;
            disppacket->DispPorts[0].dispNodeSwPort = dispnode->info.nextPort;
            disppacket->DispPorts[0].dispnode = dispnode;
            disppacket->DispPorts[0].pPortImage = (pmportp) ? &pmportp->Image[pm->SweepIndex] : NULL;
			disppacket->DispPorts[0].pPortImagePrev =
				(((pmportp) && (pm->LastSweepIndex != PM_IMAGE_INDEX_INVALID)) ? &pmportp->Image[pm->LastSweepIndex] : NULL);
            disppacket->DispPorts[0].dispNodeSwPort->flags.s.IsDispatched = 1;
            disppacket->numPorts = 1;
			if (pmportp) setPortSelectMask(disppacket->PortSelectMask, pmportp->portNum, TRUE);
            disppacket->VLSelectMask = dispnode->info.nextPort->VLSelectMask;
            //--if packet is empty copy single packet and mark packet as full

            return PM_DISP_SW_MERGE_DONE;              
        }  
		if (disppacket->numPorts) {
			if (dispnode->info.state == PM_DISP_NODE_CLR_PORT_STATUS) {
				pmFirstPort = disppacket->DispPorts[0].pmportp;
				if (pmportp && pmportp->Image[pm->SweepIndex].clearSelectMask.AsReg32 ==
						pmFirstPort->Image[pm->SweepIndex].clearSelectMask.AsReg32) {
					disppacket->numPorts++;
					if (pmportp) setPortSelectMask(disppacket->PortSelectMask, pmportp->portNum, FALSE);
					dispnode->info.nextPort->flags.s.IsDispatched = 1;
				} else return PM_DISP_SW_MERGE_NOMERGE;
			} else if (dispnode->info.state == PM_DISP_NODE_CLR_ERRORINFO) {
				disppacket->numPorts++;
				if (pmportp) setPortSelectMask(disppacket->PortSelectMask, pmportp->portNum, FALSE);
				dispnode->info.nextPort->flags.s.IsDispatched = 1;
			} else if (dispnode->info.state == PM_DISP_NODE_GET_ERRORINFO) {
				disppacket->DispPorts[disppacket->numPorts].pmportp = pmportp;
				disppacket->DispPorts[disppacket->numPorts].dispNodeSwPort = dispnode->info.nextPort;
				disppacket->DispPorts[disppacket->numPorts].dispnode = dispnode;
				disppacket->DispPorts[disppacket->numPorts].pPortImage = (pmportp) ? &pmportp->Image[pm->SweepIndex] : NULL;
				disppacket->DispPorts[disppacket->numPorts].pPortImagePrev =
					(((pmportp) && (pm->LastSweepIndex != PM_IMAGE_INDEX_INVALID)) ? &pmportp->Image[pm->LastSweepIndex] : NULL);
				disppacket->DispPorts[disppacket->numPorts].dispNodeSwPort->flags.s.IsDispatched = 1;
				disppacket->numPorts++;
				if (pmportp) setPortSelectMask(disppacket->PortSelectMask, pmportp->portNum, FALSE);
			} else {
				//check to make sure port can be combined into packet. check for similar VL Mask.
				if ((dispnode->info.nextPort->VLSelectMask | disppacket->VLSelectMask)
					== disppacket->VLSelectMask) {
					disppacket->DispPorts[disppacket->numPorts].pmportp = pmportp;
					disppacket->DispPorts[disppacket->numPorts].dispNodeSwPort = dispnode->info.nextPort;
					disppacket->DispPorts[disppacket->numPorts].dispnode = dispnode;
					disppacket->DispPorts[disppacket->numPorts].pPortImage = (pmportp) ? &pmportp->Image[pm->SweepIndex] : NULL;
					disppacket->DispPorts[disppacket->numPorts].pPortImagePrev =
						(((pmportp) && (pm->LastSweepIndex != PM_IMAGE_INDEX_INVALID)) ? &pmportp->Image[pm->LastSweepIndex] : NULL);
					disppacket->DispPorts[disppacket->numPorts].dispNodeSwPort->flags.s.IsDispatched = 1;
					disppacket->numPorts++;
					if (pmportp) setPortSelectMask(disppacket->PortSelectMask, pmportp->portNum, FALSE);
				} else return PM_DISP_SW_MERGE_NOMERGE;
			}
		}
        else {
            disppacket->DispPorts[0].pmportp = pmportp;
            disppacket->DispPorts[0].dispNodeSwPort = dispnode->info.nextPort;
            disppacket->DispPorts[0].dispnode = dispnode;
            disppacket->DispPorts[0].pPortImage = (pmportp) ? &pmportp->Image[pm->SweepIndex] : NULL;
			disppacket->DispPorts[0].pPortImagePrev =
				(((pmportp) && (pm->LastSweepIndex != PM_IMAGE_INDEX_INVALID)) ? &pmportp->Image[pm->LastSweepIndex] : NULL);
            disppacket->DispPorts[0].dispNodeSwPort->flags.s.IsDispatched = 1;
            disppacket->numPorts = 1;
			if (pmportp) setPortSelectMask(disppacket->PortSelectMask, pmportp->portNum, TRUE);
			disppacket->VLSelectMask = dispnode->info.nextPort->VLSelectMask;

			// Multi-port CA packets use their sole port's LID; do not update shared node DLID.
			if (pm_is_multi_port_ca(dispnode->info.pmnodep))
				return PM_DISP_SW_MERGE_DONE;
        }
        return PM_DISP_SW_MERGE_CONTINUE; 
    }
    else return PM_DISP_SW_MERGE_DONE;

    return PM_DISP_SW_MERGE_ERROR; //-Sanity Check

nomerge:
	if (disppacket->DispPorts && !disppacket->numPorts) {
		vs_pool_free(&pm_pool, disppacket->DispPorts);
		disppacket->DispPorts = NULL;
	}
	return PM_DISP_SW_MERGE_NOMERGE;

}	// End of MergePortIntoPacket()

size_t CalculatePortInPacket(PmDispatcherNode_t *dispnode, PmDispatcherPacket_t *disppacket)
{
	uint8   NumVLs = 0;

	switch (dispnode->info.state) {
	case PM_DISP_NODE_NONE:                      return(-1);
	case PM_DISP_NODE_CLASS_INFO:                return(-1);
	case PM_DISP_NODE_GET_DATACOUNTERS:
		if (dispnode->pm->pmFlags & STL_PM_PROCESS_VL_COUNTERS) {
			if (!disppacket->numPorts)		/* First port should set the numVLs */
				disppacket->numVLs = dispnode->info.nextPort->NumVLs;
			NumVLs = disppacket->numVLs;
		}
		if (dispnode->info.pmnodep->nodeType == STL_NODE_SW) {
			if (dispnode->info.pmnodep->u.s.PmaIsNodeClocksSupported) {
				return (sizeof(STL2_FREQUENT_COUNTERS_PORT) + (NumVLs - 1) * sizeof(STL2_FREQUENT_COUNTERS_VL));
			} else 
			{
				return (sizeof(struct _port_dpctrs) + (NumVLs - 1) * sizeof(struct _vls_dpctrs));
			}
		} else {
			if (dispnode->info.pmnodep->u.s.PmaIsNodeClocksSupported) {
				return (sizeof(STL2_ALL_COUNTERS_RSP) + (NumVLs - 1) * sizeof(STL2_ALL_COUNTERS_VL));
			} else 
			{
				return (sizeof(STL_PORT_STATUS_RSP) + (NumVLs - 1) * sizeof(struct _vls_pctrs));
			}
		}
	case PM_DISP_NODE_GET_ERRORCOUNTERS:
		if (dispnode->pm->pmFlags & STL_PM_PROCESS_VL_COUNTERS) {
			if (!disppacket->numPorts)		/* First port should set the numVLs */
				disppacket->numVLs = dispnode->info.nextPort->NumVLs;
			NumVLs = disppacket->numVLs;
		}
		if (dispnode->info.pmnodep->u.s.PmaIsNodeClocksSupported) {
			return (sizeof(STL2_INFREQUENT_COUNTERS_PORT) + (NumVLs - 1) * sizeof(STL2_INFREQUENT_COUNTERS_VL));
		} else 
		{
			return (sizeof(struct _port_epctrs) + (NumVLs - 1) * sizeof(struct _vls_epctrs));
		}
	case PM_DISP_NODE_CLR_PORT_STATUS:           return(0);
	case PM_DISP_NODE_GET_ERRORINFO:             return sizeof(struct _port_error_info);
	case PM_DISP_NODE_CLR_ERRORINFO:             return(0);
	case PM_DISP_NODE_DONE:                      return(-1);
	}
	return (-1);
}
static Status_t DispatchPacketNextStep(Pm_t *pm, PmDispatcherNode_t *dispnode, PmDispatcherPacket_t *disppacket)
{
	IB_LOG_DEBUG3_FMT(__func__,"%.*s Guid "FMT_U64" LID 0x%x Node State %u PortSelectMask[3] "FMT_U64,
		(int)sizeof(dispnode->info.pmnodep->nodeDesc.NodeString), dispnode->info.pmnodep->nodeDesc.NodeString,
		dispnode->info.pmnodep->NodeGUID, dispnode->info.dispatchLid,
		dispnode->info.state, disppacket->PortSelectMask[3]);
                
    DEBUG_ASSERT(dispnode->info.state != PM_DISP_NODE_DONE);
	if (dispnode->info.state == PM_DISP_NODE_DONE)	// safety net
		return VSTATUS_NOT_FOUND;	// nothing else to do for this port        
    dispnode->info.numOutstandingPackets++;    

	if (disppacket->numPorts > 1 && dispnode->info.state != PM_DISP_NODE_CLR_PORT_STATUS
		&& dispnode->info.state != PM_DISP_NODE_CLR_ERRORINFO)
	{
		// Sort DispPorts by Port Number, so that it will match response MAD order
		qsort(disppacket->DispPorts, (size_t)disppacket->numPorts,
			sizeof(PmDispatcherPort_t), PmDispatcherPortNumCompare);
	}
    switch (dispnode->info.state) {
	case PM_DISP_NODE_GET_DATACOUNTERS:
		if ( dispnode->info.pmnodep->nodeType == STL_NODE_FI ) {
			if (dispnode->info.pmnodep->u.s.PmaIsNodeClocksSupported) {
				return PmSendGetAllCounters(pm, dispnode, disppacket);
			} else 
			{
				return PmSendGetPortStatus(pm, dispnode, disppacket);
			}
		} else {
			dispnode->info.state = PM_DISP_NODE_GET_DATACOUNTERS;
			if (dispnode->info.pmnodep->u.s.PmaIsNodeClocksSupported) {
				return PmSendGetFrequentCounters(pm, dispnode, disppacket);
			} else 
			{
				return PmSendGetDataPortCounters(pm, dispnode, disppacket);
			}
		}
	
	case PM_DISP_NODE_GET_ERRORCOUNTERS:
		if (dispnode->info.pmnodep->u.s.PmaIsNodeClocksSupported) {
			return PmSendGetInfrequentCounters(pm, dispnode, disppacket);
		} else 
		{
			return PmSendGetErrorPortCounters(pm, dispnode, disppacket);
		}
		
	case PM_DISP_NODE_CLR_PORT_STATUS:  
		return PmSendClearPortStatus(pm, dispnode, disppacket);

	case PM_DISP_NODE_GET_ERRORINFO:
		return PmSendGetErrorInfo(pm, dispnode, disppacket);

	case PM_DISP_NODE_CLR_ERRORINFO:
		return PmSendClearErrorInfo(pm, dispnode, disppacket);

	default:
		DEBUG_ASSERT(0);	// unexpected state
		DispatchPacketDone(pm, disppacket);
		return VSTATUS_NOT_FOUND;
	}
}	// End of DispatchPacketNextStep()

// cs_send_mad callback for all operations against a whole node
// (Get(ClassPortInfo), Clear all Port Counters)
static void DispatchNodeCallback(cntxt_entry_t *entry, Status_t status, void *data, Mai_t *mad)
{
	PmDispatcherNode_t *dispnode = (PmDispatcherNode_t*)data;
	PmNode_t *pmnodep = dispnode->info.pmnodep;
	uint64_t sTime, eTime;

	if (g_pmDebugPerf) {
		(void)vs_time_get(&sTime);
	}

	IB_LOG_DEBUG3_FMT(__func__,"%.*s Guid "FMT_U64" LID 0x%x Node State %u",
		(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString,
		pmnodep->NodeGUID, dispnode->info.dispatchLid, dispnode->info.state);

	switch (dispnode->info.state) {
	case PM_DISP_NODE_CLASS_INFO:
		if (status != VSTATUS_OK || mad == NULL) {
			PmFailNodeQuery(entry, dispnode, (mad ? mad->base.method : MMTHD_GET),
				(mad ? mad->base.aid : STL_PM_ATTRIB_ID_CLASS_PORTINFO) );
			goto nextnode;	// NodeDone called on Fail
		} else if (mad->base.status != MAD_STATUS_SUCCESS) {
			PmMadFailNodeQuery(entry, mad, dispnode);
			goto nextnode;	// NodeDone called on Fail
		} else if (mad->base.aid != STL_PM_ATTRIB_ID_CLASS_PORTINFO) {
			PmMadAttrWrongNodeQuery(entry, mad, dispnode);
			goto nextnode;	// NodeDone called on Fail
		} else {
			// A response DLID belongs to this MAD, not shared PmNode state.
			if (FSUCCESS != ProcessPmaClassPortInfo(pmnodep,(STL_CLASS_PORT_INFO*)mad->data) ) {
				PmFailNodeQuery(entry, dispnode, mad->base.method, mad->base.aid);
				goto nextnode;	// NodeDone called on Fail
			}
		}
		break;
	default:
		ASSERT(0);	// or log error
	}

	if (g_pmDebugPerf) {
		PmDispatcherPerfCalcPost(dispnode->pm, mad, entry, pmnodep);
	}
	cs_cntxt_retire_nolock( entry, &dispnode->pm->Dispatcher.cntx  );

	if (VSTATUS_OK == DispatchNodeNextStep(dispnode->pm, pmnodep, dispnode))
		goto done;
	// if NodeNextStep returns ! OK, then Node will be done

nextnode:
	// fails above which goto nextport will also have called done
	DEBUG_ASSERT(dispnode->info.state == PM_DISP_NODE_DONE);

	// loops til finds a node or none left, wake main thread if all done
	(void)DispatchNextNode(dispnode->pm, dispnode);
done:
	if (g_pmDebugPerf) {
		(void)vs_time_get(&eTime);
		dispnode->pm->Dispatcher.perf_stats.callback_calc_time += (eTime - sTime);
	}
}	// End of DispatchNodeCallback()

// given node is completed
static void DispatchNodeDone(Pm_t *pm, PmDispatcherNode_t *dispnode)
{
	IB_LOG_DEBUG3_FMT(__func__,"%.*s Guid "FMT_U64" LID 0x%x",
		(int)sizeof(dispnode->info.pmnodep->nodeDesc.NodeString),
		dispnode->info.pmnodep->nodeDesc.NodeString,
		dispnode->info.pmnodep->NodeGUID, dispnode->info.dispatchLid);

	DEBUG_ASSERT(dispnode->info.state != PM_DISP_NODE_DONE);
	// we handle this once when all ports done, hence we will only increment
	// once even if multiple ports fail in the same node
	if (dispnode->info.u.s.failed) {
		pm->Image[pm->SweepIndex].NoRespNodes++;
		INCREMENT_PM_COUNTER(pmCounterPmNoRespNodes);
	}
	dispnode->info.state = PM_DISP_NODE_DONE;
        if(dispnode->info.activePorts) {
            vs_pool_free(&pm_pool, dispnode->info.activePorts);
            dispnode->info.activePorts = NULL;
        }

	pm->Dispatcher.numOutstandingNodes--;
}

// -------------------------------------------------------------------------
// PM Sweep Main Loop
// -------------------------------------------------------------------------

// returns number of nodes started,
// if 0 then caller need not wait, nothing to do
// caller should check for EngineShutdown before calling
static Status_t DispatcherStartSweepAllNodes(Pm_t *pm)
{
	PmImage_t *pmimagep = &pm->Image[pm->SweepIndex];
	PmDispatcherNode_t *dispnode;
	uint16 slot;

	cs_cntxt_lock(&pm->Dispatcher.cntx);
	// initialize Dispatcher for a new sweep
	pm->Dispatcher.nextLid = 1;
	pm->Dispatcher.numOutstandingNodes = 0;
	pm->Dispatcher.postedEvent = 0;
	for (slot=0; slot < pm_config.MaxParallelNodes; ++slot) {
		pm->Dispatcher.DispNodes[slot].info.pmnodep = NULL;
		pm->Dispatcher.DispNodes[slot].info.state = PM_DISP_NODE_NONE;
	}
	for (slot = 0,dispnode = &pm->Dispatcher.DispNodes[slot];
		slot < pm_config.MaxParallelNodes && pm->Dispatcher.nextLid <=pmimagep->maxLid;
		) {
		if (VSTATUS_OK == DispatchNextNode(pm, dispnode))
			dispnode++,slot++;
	}
	cs_cntxt_unlock(&pm->Dispatcher.cntx);
	return slot;	// number of nodes started
}

// returns OK if a node was dispatched, returns NOT_FOUND if none dispatched
static Status_t DispatchNextNode(Pm_t *pm, PmDispatcherNode_t *dispnode)
{
	PmImage_t *pmimagep = &pm->Image[pm->SweepIndex];

	if (pm_shutdown || g_pmEngineState != PM_ENGINE_STARTED) {
		IB_LOG_INFO0("PM Engine shut down requested");
		goto abort;
	}
	while (pm->Dispatcher.nextLid <= pmimagep->maxLid) {
		STL_LID lid = pm->Dispatcher.nextLid;
		PmNode_t *pmnodep = pmimagep->LidMap[lid];
		pm->Dispatcher.nextLid++;
		if (! pmnodep)
			continue;
		// we only keep active LIDed ports in LidMap
		PmPort_t *pmportp = pm_node_lided_port(pmnodep, lid, pm->SweepIndex);
		if (! pmportp)
			continue;
		DEBUG_ASSERT(pmportp->Image[pm->SweepIndex].u.s.active);

		// Multi-port HFIs occupy LidMap per active port; dispatch the primary LID so PmaAvoid is counted once.
		if (! pm_is_primary_lid(pmnodep, lid, pm->SweepIndex))
			continue;

		if (pmnodep->u.s.PmaAvoid) { // ! NodeHasPma(nodep)
			PmSkipNode(pm, pmnodep); // No PMA
			continue;
		}

		if (VSTATUS_OK == DispatchNode(pm, pmnodep, lid, dispnode))
			return VSTATUS_OK;
	}
abort:
	// be sure we only post event once per sweep
	if (! pm->Dispatcher.numOutstandingNodes && ! pm->Dispatcher.postedEvent) {
		pm->Dispatcher.postedEvent = 1;
		vs_event_post(&pm->Dispatcher.sweepDone, VEVENT_WAKE_ONE, (Eventset_t)1);
	}
	return VSTATUS_NOT_FOUND;
}

static FSTATUS
PmSweepAllVPortCounters(Pm_t *pm)
{
	cl_map_item_t *nodeItem;
	Eventset_t events;
	Status_t rc;
	uint32 queried = 0;
	uint32 failed = 0;

	if (pm_shutdown || g_pmEngineState != PM_ENGINE_STARTED)
		return FNOT_DONE;

	IB_LOG_INFO0("START Sweeping All VPort Counters...");
	cs_cntxt_lock(&pm->Dispatcher.cntx);
	pm->Dispatcher.numOutstandingVPortQueries = 0;
	pm->Dispatcher.numFailedVPortQueries = 0;
	pm->Dispatcher.vportSweepIssuing = TRUE;
	pm->Dispatcher.vportSweepPosted = FALSE;

	for (nodeItem = cl_qmap_head(&pm->AllNodes);
		nodeItem != cl_qmap_end(&pm->AllNodes); nodeItem = cl_qmap_next(nodeItem)) {
		PmNode_t *pmnodep = PARENT_STRUCT(nodeItem, PmNode_t, AllNodesEntry);
		uint8 portNum;

		pmnodep->vportQueried = 0;
		pmnodep->vportFailed = 0;
		if (pmnodep->nodeType != STL_NODE_FI ||
			!pmnodep->u.s.PmaIsVirtualizationSupported || !pmnodep->up.caPorts)
			continue;

		for (portNum = 0; portNum <= pmnodep->numPorts; ++portNum) {
			PmPort_t *pmportp = pmnodep->up.caPorts[portNum];
			cl_map_item_t *item;

			if (!pmportp)
				continue;
			for (item = cl_qmap_head(&pmportp->vportMap);
				item != cl_qmap_end(&pmportp->vportMap); item = cl_qmap_next(item)) {
				PmVPort_t *pmvportp =
					(PmVPort_t *)cl_qmap_obj((cl_map_obj_t *)item);

				if (!pmvportp->valid)
					continue;
				pm->Dispatcher.numOutstandingVPortQueries++;
				queried++;
				pmnodep->vportQueried++;
				if (PmSendGetVPortCounters(pm, pmnodep, pmvportp) != VSTATUS_OK) {
					PmVPortRecordFailure(pmnodep, pmvportp,
						"request could not be sent", pmvportp->lastErrStatus);
					pm->Dispatcher.numFailedVPortQueries++;
					PmVPortQueryComplete(pm);
				}
			}
		}
	}

	pm->Dispatcher.vportSweepIssuing = FALSE;
	if (pm->Dispatcher.numOutstandingVPortQueries == 0 && !pm->Dispatcher.vportSweepPosted) {
		pm->Dispatcher.vportSweepPosted = TRUE;
		vs_event_post(&pm->Dispatcher.vportSweepDone, VEVENT_WAKE_ONE, (Eventset_t)1);
	}
	cs_cntxt_unlock(&pm->Dispatcher.cntx);

	do {
		rc = vs_event_wait(&pm->Dispatcher.vportSweepDone, VTIMER_1S, (Eventset_t)1, &events);
	} while (rc == VSTATUS_TIMEOUT);

	failed = pm->Dispatcher.numFailedVPortQueries;

	// One summary per physical node, however many of its VPorts failed.
	for (nodeItem = cl_qmap_head(&pm->AllNodes);
		nodeItem != cl_qmap_end(&pm->AllNodes); nodeItem = cl_qmap_next(nodeItem)) {
		PmNode_t *pmnodep = PARENT_STRUCT(nodeItem, PmNode_t, AllNodesEntry);

		if (!pmnodep->vportFailed)
			continue;
		IB_LOG_WARN_FMT(__func__,
			"%.*s Guid "FMT_U64": %u of %u VPortCounters queries failed; first: %s (%d) "
			"VPort GUID "FMT_U64" LID 0x%x Index %u",
			(int)sizeof(pmnodep->nodeDesc.NodeString), pmnodep->nodeDesc.NodeString,
			pmnodep->NodeGUID, pmnodep->vportFailed, pmnodep->vportQueried,
			pmnodep->vportFailReason ? pmnodep->vportFailReason : "unknown",
			(int)pmnodep->vportFailStatus, pmnodep->vportFailGuid,
			pmnodep->vportFailLid, (unsigned int)pmnodep->vportFailIndex);
	}
	IB_LOG_INFO_FMT(__func__, "DONE Sweeping All VPort Counters, %u queried, %u failed", queried, failed);
	if (pm_shutdown || g_pmEngineState != PM_ENGINE_STARTED)
		return FNOT_DONE;
	return FSUCCESS;
}

FSTATUS PmSweepAllPortCounters(Pm_t *pm)
{
	PmImage_t *pmimagep = &pm->Image[pm->SweepIndex];
	Eventset_t events;
	Status_t rc;

	IB_LOG_INFO0("START Sweeping All Port Counters...");
	pmimagep->NoRespNodes = pmimagep->NoRespPorts = 0;
	pmimagep->SkippedNodes = pmimagep->SkippedPorts = 0;
	pmimagep->UnexpectedClearPorts = 0;
	pmimagep->DowngradedPorts = 0;
	pmimagep->ErrorInfoPorts = 0;
	(void)PmClearAllNodes(pm);	// clear link based counts

	(void)DispatcherStartSweepAllNodes(pm);
	do {
		rc = vs_event_wait(&pm->Dispatcher.sweepDone, VTIMER_1S, (Eventset_t)1, &events);
	} while (rc == VSTATUS_TIMEOUT);

	IB_LOG_INFO0("DONE Sweeping All Port Counters");
	if (pmimagep->NoRespPorts)
		IB_LOG_WARN_FMT(__func__, "Unable to get %u Ports on %u Nodes", pmimagep->NoRespPorts, pmimagep->NoRespNodes);
	if (pmimagep->UnexpectedClearPorts)
		IB_LOG_WARN_FMT(__func__, "%u Ports were unexpectedly cleared", pmimagep->UnexpectedClearPorts);
	if (pmimagep->DowngradedPorts)
		IB_LOG_INFO_FMT(__func__, "%u Ports were Downgraded", pmimagep->DowngradedPorts);
	if (g_pmDebugPerf) {
		PmDispatcherPerfEnd(pm);
	}

	if (PmSweepAllVPortCounters(pm) != FSUCCESS)
		return FNOT_DONE;

	if (pm_shutdown || g_pmEngineState != PM_ENGINE_STARTED)
		return FNOT_DONE;
	return FSUCCESS;
}

// -------------------------------------------------------------------------
// PM Dispatch Initialization
// -------------------------------------------------------------------------

Status_t PmDispatcherInit(Pm_t *pm)
{
	struct PmDispatcher_s *disp = &pm->Dispatcher;
	PmDispatcherNode_t *dispnode;
	Status_t status;
	uint32 size;
	uint16 slot;
	uint64_t timeout=0;

	memset(disp, 0, sizeof(*disp));

	disp->cntx.hashTableDepth = CNTXT_HASH_TABLE_DEPTH;
	disp->cntx.poolSize = pm_config.MaxParallelNodes * pm_config.PmaBatchSize;
	disp->cntx.maxRetries = pm_config.MaxRetries;
	disp->cntx.ibHandle = hpma;
	disp->cntx.resp_queue = NULL;	// no need for a resp queue
	disp->cntx.totalTimeout = (pm_config.RcvWaitInterval * pm_config.MaxRetries * 1000);
	if (pm_config.MinRcvWaitInterval) {
		timeout = pm_config.MinRcvWaitInterval * 1000;
		disp->cntx.MinRespTimeout = timeout;
	} else {
		timeout = pm_config.RcvWaitInterval * 1000;
		disp->cntx.MinRespTimeout = 0;
	}
	disp->cntx.errorOnSendFail = 1;
#ifdef IB_STACK_OPENIB
	// for openib we let umad do the timeouts.  Hence we add 1 second to
	// the timeout as a safety net just in case umad loses our response.
	disp->cntx.timeoutAdder = VTIMER_1S;
#endif
	status = cs_cntxt_instance_init(&pm_pool, &disp->cntx, timeout);
	if (status != VSTATUS_OK) {
		IB_LOG_ERRORRC("Failed to create Dispatcher Context rc:", status);
		goto fail;
	}

	status = vs_event_create(&disp->sweepDone, (unsigned char*)"PM Sweep Done",
					(Eventset_t)0);
	if (status != VSTATUS_OK) {
		IB_LOG_ERRORRC("Failed to create Dispatcher Event rc:", status);
		goto freecontext;
	}
	/* Event names are limited to VS_NAME_MAX (16) bytes including the
	 * NUL terminator (see vs_event_create()/VS_NAME_MAX in vs_g.h);
	 * keep this name at or below 15 characters. */
	status = vs_event_create(&disp->vportSweepDone, (unsigned char*)"PM VPort Swp",
					(Eventset_t)0);
	if (status != VSTATUS_OK) {
		IB_LOG_ERRORRC("Failed to create VPort Dispatcher Event rc:", status);
		goto freeevent;
	}

	size = sizeof(PmDispatcherNode_t)*pm_config.MaxParallelNodes;
	status = vs_pool_alloc(&pm_pool, size, (void*)&disp->DispNodes);
	if (status != VSTATUS_OK || !disp->DispNodes) {
		IB_LOG_ERRORRC("Failed to allocate Dispatcher Nodes rc:", status);
		goto freevportevent;
	}
	memset(disp->DispNodes, 0, size);

	for (dispnode=&disp->DispNodes[0], slot=0; slot<pm_config.MaxParallelNodes; ++slot,++dispnode) {
		uint8 pslot;
		dispnode->pm = pm;
		size = sizeof(PmDispatcherPacket_t)*pm_config.PmaBatchSize;
		status = vs_pool_alloc(&pm_pool, size, (void*)&dispnode->DispPackets);
		if (status != VSTATUS_OK || !dispnode->DispPackets) {
			IB_LOG_ERRORRC("Failed to allocate Dispatcher Packets rc:", status);
			goto freeports;
		}
		dispnode->info.activePorts=NULL;
		memset(dispnode->DispPackets, 0, size);
		for (pslot=0; pslot<pm_config.PmaBatchSize; ++pslot)
			dispnode->DispPackets[pslot].dispnode = dispnode;
	}

	return VSTATUS_OK;

freeports:
	for (dispnode=&disp->DispNodes[0], slot=0; slot<pm_config.MaxParallelNodes; ++slot,++dispnode) {
		if (dispnode->DispPackets)
			vs_pool_free(&pm_pool, dispnode->DispPackets);
	}
	vs_pool_free(&pm_pool, disp->DispNodes);
freevportevent:
	vs_event_delete(&disp->vportSweepDone);
freeevent:
	vs_event_delete(&disp->sweepDone);
freecontext:
	(void)cs_cntxt_instance_free(&pm_pool, &disp->cntx);
fail:
	return VSTATUS_BAD;
}

void PmDispatcherDestroy(Pm_t *pm)
{
	struct PmDispatcher_s *disp = &pm->Dispatcher;
	uint32_t slot;

	for (slot=0; slot<pm_config.MaxParallelNodes; ++slot) {
		if (disp->DispNodes[slot].DispPackets)
			vs_pool_free(&pm_pool, disp->DispNodes[slot].DispPackets);
	}
	vs_pool_free(&pm_pool, disp->DispNodes);
	vs_event_delete(&disp->vportSweepDone);
	vs_event_delete(&disp->sweepDone);
	(void)cs_cntxt_instance_free(&pm_pool, &disp->cntx);
}
