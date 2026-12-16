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

//===========================================================================//
//                                       //
// FILE NAME                                     //
//    sm_utility.c                               //
//                                       //
// DESCRIPTION                                   //
//    This file contains the SM utility routines (like those that        //
//    format MADs, etc.                              //
//                                       //
// DATA STRUCTURES                               //
//    None                                   //
//                                       //
// FUNCTIONS                                     //
//    sm_setup_node     get NodeInfo and PortInfo for node       //
//    sm_initialize_port    setup port for real work             //
//                                       //
// DEPENDENCIES                                  //
//    ib_mad.h                                   //
//    ib_status.h                                //
//                                       //
//                                       //
//===========================================================================//

#include <stdlib.h>
#include "os_g.h"
#include "ib_status.h"
#include "ib_mad.h"
#include "ib_macros.h"
#include "ib_sa.h"
#include "cs_g.h"
#include "cs_csm_log.h"
#include "mai_g.h"
#include "sm_counters.h"
#include "sm_l.h"
#include "sm_activate.h"
#include "sa_l.h"
#include "stl_cca.h"
#include "sm_dbsync.h"
#include "cs_context.h"
#include "if3.h"
#include "topology.h"
#include "iquickmap.h"
#include "sm_pkeys.h"
#if defined(__VXWORKS__)
#include "bspcommon/h/usrBootManager.h"
#endif

#ifdef IB_STACK_OPENIB
#include "mal_g.h"
#endif
#include "iba/stl_sm_priv.h"
#include "time.h"
#ifdef __VXWORKS__
#include "UiUtil.h"
#endif

extern Lock_t tid_lock;
extern uint32_t sm_instance;
//#define TRACK_SEARCHES

uint32_t sm_node_guid_cnt = 0;
uint32_t sm_node_id_cnt = 0;
uint32_t sm_port_guid_cnt = 0;

boolean lid_space_exhausted = FALSE;
uint32_t sm_port_id_cnt = 0;
uint32_t sm_np_id_cnt = 0;
STL_LID sm_port_lid_cnt = 0;
STL_LID sm_np_lid_cnt = 0;
uint32_t sm_switch_id_cnt = 0;
uint32_t sm_port_node_cnt = 0;
uint32_t smDebugDynamicAlloc = 0;
uint32_t smDebugDynamicPortAlloc = 0;

// list of nodes/ports removed for various reasons
static RemovedEntities_t sm_removedEntities;

/*
 * Missing device queue. Keeps track of devices
 * that have disappeared from fabric for LID-recycling.
 */
static MissingLidEntry_t *missingDevHead = NULL;
static MissingLidEntry_t *missingDevTail = NULL;

/*
 * SR-IOV LID block reservations, one bit per LID, allocated with lidmap.
 * A set bit marks a LID held back for the VPorts of the HFI port whose LID is
 * the base of the aligned block of sm_config.sriov_lid_block_size LIDs that
 * contains it (the base bit itself is never set).  All zero unless
 * SrIovDeviceGroup is configured, in which case every LID decision is the same
 * as without the bitmap.
 */
static uint32_t *sm_lid_resv = NULL;
/*
 * LIDs reported or held by end ports and VPorts in sweep sm_lid_claimed_pass,
 * built once per sweep on first use so SR-IOV block checks are O(block size).
 */
static uint32_t *sm_lid_claimed = NULL;
static uint32_t sm_lid_claimed_pass;
static Topology_t *sm_lid_claimed_topop;
#define SM_LID_RESV_BYTES() \
	((size_t)((STL_GET_UNICAST_LID_MAX() >> 5) + 1) * sizeof(uint32_t))

/* A failed sweep keeps topology_passcount, so drop the cache explicitly. */
void
sm_lid_claimed_invalidate(void)
{
	IB_ENTER(__func__, 0, 0, 0, 0);
	sm_lid_claimed_topop = NULL;
	IB_EXIT(__func__, 0);
}

static void
sm_lidmap_remove_missing(MissingLidEntry_t *m);

extern FabricData_t preDefTopology;
static void sm_util_free_port(Port_t * portp);

static STL_LID sm_find_next_lid(uint8_t lmc);
static STL_LID sm_clear_lid(Port_t * portp);
static int sm_lidmap_pop_and_search(STL_LID *lid, STL_LID delta);

/*
 * SR-IOV LID block helpers.  Blocks are aligned to sriov_lid_block_size and
 * the owning port's LID is the block base, so the owner of a reserved LID l is
 * the PortGUID bound to lidmap[l & ~(size - 1)]; no owner table is needed.
 */
static __inline__ boolean
sm_lid_reserved(STL_LID l)
{
	return sm_lid_resv && (sm_lid_resv[l >> 5] & (1U << (l & 31)));
}

/* Free for anyone: unassigned and not held back for some port's VPorts. */
static __inline__ boolean
sm_lid_free(STL_LID l)
{
	return lidmap[l].guid == 0 && !sm_lid_reserved(l);
}

/* A reserved LID may only be used by the port owning its block (or its VPorts). */
static __inline__ boolean
sm_lid_resv_allows(STL_LID l, Guid_t owner)
{
	if (!sm_lid_reserved(l))
		return TRUE;
	return lidmap[l & ~(sm_config.sriov_lid_block_size - 1)].guid == owner;
}

/* TRUE if @c base is the base of a block that currently has reservations. */
static __inline__ boolean
sm_lid_block_reserved(STL_LID base)
{
	uint32_t size = sm_config.sriov_lid_block_size;

	return sm_lid_resv && size >= 2 && base != STL_LID_RESERVED &&
		base <= STL_GET_UNICAST_LID_MAX() && !(base & (size - 1)) &&
		sm_lid_reserved(base + 1);
}

static void
sm_lid_reserve_block(STL_LID base, uint32_t size)
{
	STL_LID l;

	for (l = base + 1; l < base + size; ++l)
		sm_lid_resv[l >> 5] |= (1U << (l & 31));
}

static void
sm_lid_release_block(STL_LID base, uint32_t size)
{
	STL_LID l;

	for (l = base + 1; l < base + size; ++l)
		sm_lid_resv[l >> 5] &= ~(1U << (l & 31));
}

/* Release the block based at @c base if it is reserved and owned by @c guid. */
static void
sm_lid_release_owned_block(STL_LID base, Guid_t guid)
{
	if (!sm_lid_block_reserved(base) || lidmap[base].guid != guid)
		return;

	sm_lid_release_block(base, sm_config.sriov_lid_block_size);
	if (sm_config.sm_debug_lid_assign)
		IB_LOG_INFINI_INFO_FMT(__func__,
			"release SR-IOV LID block for port " FMT_U64 ": lids 0x%x-0x%x",
			guid, base, base + sm_config.sriov_lid_block_size - 1);
}

/* return ascii sm state */
const char *
sm_getStateText(uint32_t state)
{
	switch (state) {
	case SM_STATE_NOTACTIVE:
		return ("NOTACTIVE");
	case SM_STATE_DISCOVERING:
		return ("DISCOVERING");
	case SM_STATE_STANDBY:
		return ("STANDBY");
	case SM_STATE_MASTER:
		return ("MASTER");
	default:
		return ("INVALID STATE");
	}
}

//----------------------------------------------------------------------------//

char *
sm_getAttributeIdText(uint32_t aid)
{
	switch (aid) {
	case (1): 		return "CLASSPORTINFO"; break;
	case (2): 		return "NOTICE"; break;
	case (3): 		return "INFORMINFO"; break;
	case (0x10): 	return "NODE DESCRIPTION"; break;
	case (0x11): 	return "NODEINFO"; break;
	case (0x12):	return "SWITCHINFO"; break;
	case (0x14):	return "(IB) GUIDINFO"; break;
	case (0x15):	return "PORTINFO"; break;
	case (0x16):	return "PARTITION TABLE"; break;
	case (0x17):	return "SL2SC TABLE"; break;
	case (0x18):	return "VLARB TABLE"; break;
	case (0x19):	return "LFT"; break;
	case (0x1A):	return "(IB) RFT"; break;
	case (0x1B):	return "MFT"; break;
	case (0x20):	return "SMINFO"; break;
	case (0x30):	return "(IB) VENDORDIAG"; break;
	case (0x31):	return "LEDINFO"; break;
	case (0x32):	return "CABLEINFO"; break;
	case (0x80):	return "AGGREGATE"; break;
	case (0x81):	return "SC2SC MAPPING TABLE"; break;
	case (0x82):	return "SC2SL MAPPING TABLE"; break;
	case (0x83):	return "SC2VLR MAPPING TABLE"; break;
	case (0x84):	return "SC2VLT MAPPING TABLE"; break;
	case (0x85):	return "SC2VLNT MAPPING TABLE"; break;
	case (0x86):	return "SWITCH LIFETIME"; break;
	case (0x87):	return "PORT STATE"; break;
	case (0x88):	return "PGFT"; break;
	case (0x89):	return "PORT GROUP"; break;
	case (0x8a):	return "BUFFER CONTROL"; break;
	case (0x8b):	return "CONGESTION INFO"; break;
	case (0x8c):	return "SWITCH CONGESTION LOG"; break;
	case (0x8d):	return "SWITCH CONGESTION SETTING"; break;
	case (0x8e):	return "SWITCH PORT CONGESTION SETTING"; break;
	case (0x8f):	return "HFI CONGESTION LOG"; break;
	case (0x90):	return "HFI CONGESTION SETTING"; break;
	case (0x91):	return "HFI CONGESTION CONTROL TABLE"; break;
	case (0x92):    return "BW ARBITRATION TABLE"; break;
	case (0x93):    return "HFT"; break;
	case (0x94):    return "SC2SC MULTI SET"; break;
	case (0x95):    return "EXTENDED BUFFER CONTROL"; break;
	case (0x96):    return "SWITCH CONGESTION EXCHANGE"; break;
	case (0x97):    return "SL PAIRS"; break;
	case (0x98):    return "HFT CONTROL"; break;
	case (0x99):    return "HFT SELECT"; break;
	case (0x9A):    return "HFT TABLE CONTROL"; break;
	case (0x9B):    return "HFT OVERRIDE"; break;
	case (0xff19):	return "(IB) Port LFT"; break;
	case (0xff12):	return "(IB) VENDOR SWITCHINFO"; break;
	case (0xff21):	return "(IB) PORT GROUP"; break;
	case (0xff22):	return "(IB) AR LIDMASK"; break;
	default: 		return "UNKNOWN AID"; break;
	}
}


//Returns text of Mad Status, Mad status is a bitfield and this only returns
//one text code maximum.  Could rework to dynamically build string with all
//codes
char *
sm_getMadStatusText(uint16_t status)
{
	status = status & MAD_STATUS_MASK;
	if(status == MAD_STATUS_OK) return "OK";
	else if(status == MAD_STATUS_BUSY) return "Busy";
	else if(status == MAD_STATUS_REDIRECT) return "Redirect";
	else if(status == MAD_STATUS_BAD_CLASS) return "Bad Class";
	else if(status == MAD_STATUS_BAD_METHOD) return "Bad Method";
	else if(status == MAD_STATUS_BAD_ATTR) return "Bad Attribute";
	else if(status == MAD_STATUS_BAD_FIELD) return "Bad Field / Invalid";
	else return "Unknown";
}

//
// Renders a path into a string for logging.
//
// Takes an explicit path length to support rendering paths straight out of
// packet buffers.
//
#define PATH_STRING_MAX_LEN (IBA_MAX_PATHSIZE * 4 + 7) // "Path[...]\0"
void smGetPathString(uint8_t *path, size_t pathlen, char *buf, size_t buflen)
{
	int i, end;

	memset(buf, 0, buflen);

	cs_snprintfcat(&buf, &buflen, "Path[");

	for (i = 1, end = MIN(pathlen, IBA_MAX_PATHSIZE); i <= end; ++i) {
		if (i > 1) cs_snprintfcat(&buf, &buflen, " ");
		cs_snprintfcat(&buf, &buflen, "%d", path[i]);
	}

	cs_snprintfcat(&buf, &buflen, "]");
}

//
// Renders a node into an informational string for logging.
//
#define NODE_STRING_MAX_LEN 500
static void
smGetNodeString(uint8_t *path, STL_LID lid, Node_t *node, Port_t *port,
	char *buff, size_t buffLen)
{
	int i;
	int pIndex = -1;

	memset(buff, 0, buffLen);

	// If we have a path supplied, lets add it to buffer
	if (path != NULL){
		cs_snprintfcat(&buff, &buffLen, "Path:{%d}[", path[0]);
		if(path[0] == 0)
		{
			cs_snprintfcat(&buff, &buffLen, "Local Port");
			if (!node && sm_topop) 
				node = sm_topop->node_head;
		} else {
			uint8_t path_max = MIN((int)path[0], 10);
			for (i = 1; i <= path_max; i++) {
				cs_snprintfcat(&buff, &buffLen, "%2d ", path[i]);
			}
			if (!node && sm_topop) {
				if (lid == STL_LID_RESERVED || lid == STL_LID_PERMISSIVE) {
					// pure DR: resolve path normally
					node = sm_find_node_by_path(sm_topop, NULL, path);
				} else {
					// mixed LR-DR: find node at beginning of DR path via LID
					sm_find_node_and_port_lid(sm_topop, lid, &node);
					if (node)
						node = sm_find_node_by_path(sm_topop, node, path);
				}
			}
		}
		cs_snprintfcat(&buff, &buffLen, "]");
	}

	// If we have a port - then the port index is valid
	if (port)
		pIndex = port->index;

	// If we don't have a node but we do have a lid, lets try to look it up in
	// topo
	if (lid){
		cs_snprintfcat(&buff, &buffLen, " Lid:[0x%x]", lid);
		if(!node && (lid <= STL_GET_UNICAST_LID_MAX()) && sm_topop)
			port = sm_find_node_and_port_lid(sm_topop, lid, &node);

		// If we just found the node by its LID, and its not a switch
		// then the pIndex is valid.
		if (port && node && (node->nodeInfo.NodeType != NI_TYPE_SWITCH)) {
			pIndex = port->index;
		}
	}

	// Print node info if we have it
	if (node) {
		if (pIndex!=-1) {
			cs_snprintfcat(&buff, &buffLen, " NodeGUID:[" FMT_U64 "] NodeDesc:[%s] PortIndex:[%d]",
				node->nodeInfo.NodeGUID, node->nodeDesc.NodeString, pIndex);
		} else {
			cs_snprintfcat(&buff, &buffLen, " NodeGUID:[" FMT_U64 "] NodeDesc:[%s] PortIndex:[unknown]",
				node->nodeInfo.NodeGUID, node->nodeDesc.NodeString);
		}
	} else {
		cs_snprintfcat(&buff, &buffLen, " [Can't find node in topology!]");
	}
}

void
smLogHelper(uint32_t level, const char *function, char *preamble, int aid, uint64_t tid,
			char *trailertxt, uint32_t final)
{
	cs_log(level, function, "%s AID[0x%x] '%s' with TID " FMT_U64 ", %s=%.8X",
		   preamble, aid, sm_getAttributeIdText(aid), tid, trailertxt, final);
}

Status_t
sm_validate_incoming_mad(Mai_t * out_mad, Mai_t * in_mad)
{
	Status_t status = VSTATUS_OK;	
	char nodeString[NODE_STRING_MAX_LEN];

	if (sm_config.sma_spoofing_check) {
		// If the mad was an error (oh no!), actually time it out
		if (in_mad->type == MAI_TYPE_ERROR) {
			status = VSTATUS_TIMEOUT;
			return status;
		}
		// GEN 2 M_KEY HANDLING GOES HERE
		((DRStlSmp_t *) (in_mad->data))->M_Key = 0;

		// Directed Route Return Path Validation
		if (out_mad->base.mclass == MAD_CV_SUBN_DR) {
			DRStlSmp_t *out_dr = (DRStlSmp_t *)out_mad->data;
			DRStlSmp_t *in_dr = (DRStlSmp_t *)in_mad->data;

			uint8_t outHops = MIN(out_mad->base.hopCount, IBA_MAX_PATHSIZE);
			uint8_t inHops = MIN(in_mad->base.hopCount, IBA_MAX_PATHSIZE);

			if (sm_topop->node_head && outHops > 0 &&
				(outHops != inHops || memcmp(out_dr->InitPath, in_dr->InitPath, sizeof(out_dr->InitPath)) != 0))
			{
				const char errorStr[] = "<path unrealizable>";
				STL_LID drlid = out_dr->DrSLID;
				uint8_t outHops = MIN(out_mad->base.hopCount, IBA_MAX_PATHSIZE);
				uint8_t inHops = MIN(in_mad->base.hopCount, IBA_MAX_PATHSIZE);
				char outPathString[PATH_STRING_MAX_LEN];
				char inPathString[PATH_STRING_MAX_LEN];
				Node_t *node = NULL;
				Port_t *port = NULL;

				// for logging, try to resolve the node neighboring the
				// destination using only the outbound (trusted) path.  keep in
				// mind the path can be pure DR or mixed LR-DR
				//
				// FIXME: this topology access needs to go away or be
				// implemented properly, as it is currently a data race.
				// for now, it is a requirement to lookup and render node info

				// resolve the LR portion of the path
				node = sm_topop->node_head;
				if (drlid != STL_LID_RESERVED && drlid != STL_LID_PERMISSIVE) {
					sm_find_node_and_port_lid(sm_topop, drlid, &node);
				}

				if (outHops > 1) {
					// from the LID-routed node, resolve the DR portion to the
					// neighbor of the destination node (trim path by 1)
					uint8_t path[outHops];
					path[0] = outHops - 1;
					memcpy(path + 1, out_dr->InitPath + 1, outHops - 1);
					node = sm_find_node_by_path(sm_topop, node, path);
				}

				if (node) {
					port = sm_find_node_port(sm_topop, node, out_dr->InitPath[outHops]);

					smGetNodeString(NULL,
						sm_valid_port(port) ? port->portData->portInfo.LID : 0,
						node, port, nodeString, NODE_STRING_MAX_LEN);
				}

				// render the raw paths
				smGetPathString(out_dr->InitPath, outHops, outPathString, PATH_STRING_MAX_LEN);
				smGetPathString(in_dr->InitPath, inHops, inPathString, PATH_STRING_MAX_LEN);
				
				IB_LOG_WARN_FMT(__func__,
					"Dropping packet, InitPaths do not match for TID[" FMT_U64
					"] on request with AID[0x%x] '%s'. DestNodeGuid[" FMT_U64
					"] Neighbor[%s] OutboundPath[%s] InboundPath[%s]",
					out_mad->base.tid, out_mad->base.aid, sm_getAttributeIdText(out_mad->base.aid), 
					sm_valid_port(port) ? port->portData->portInfo.NeighborNodeGUID : 0,
					node ? nodeString : errorStr, outPathString, inPathString);
				
				status = VSTATUS_TIMEOUT;
			}
		}
		// SLID/DLID Validation
		if (out_mad->addrInfo.dlid != in_mad->addrInfo.slid) {
			IB_LOG_WARN_FMT(__func__,
							"Dropping packet, Source lid 0x%x does not match request destination lid 0x%x for TID ["
							FMT_U64
							"] on request with MClass: 0x%02x, Method: 0x%02x, Attr: %s",
							in_mad->addrInfo.slid, out_mad->addrInfo.dlid, out_mad->base.tid,
							out_mad->base.mclass, out_mad->base.method, sm_getAttributeIdText(out_mad->base.aid));
			status = VSTATUS_TIMEOUT;
		}
	}

#if 1
	/* 
	 * WORKAROUND: FM receiving an invalid management PKEY in response SMA packets
	 *
	 * This is a temporary workaround to ignore the invalid management PKEY in the
	 * response SMA packet, until the bug is fixed in the JKR Host Driver.
	 */
    if (out_mad->addrInfo.pkey != STL_DEFAULT_FM_PKEY
        || (in_mad->addrInfo.pkey != STL_DEFAULT_FM_PKEY && in_mad->addrInfo.pkey != STL_DEFAULT_CLIENT_PKEY)) {
		if (out_mad->base.mclass == MAD_CV_SUBN_DR) {
			DRStlSmp_t *in_dr = (DRStlSmp_t *)in_mad->data;
			uint8_t hops = MIN(in_mad->base.hopCount, IBA_MAX_PATHSIZE);
			uint8_t path[hops + 1];
			path[0] = hops;
			memcpy(path + 1, in_dr->InitPath + 1, hops);
			smGetNodeString(path, in_dr->DrSLID, NULL, NULL, nodeString, NODE_STRING_MAX_LEN);
		} else {
			smGetNodeString(NULL, in_mad->addrInfo.slid, NULL, NULL, nodeString, NODE_STRING_MAX_LEN);
		}
		/*IB_LOG_WARN_FMT(__func__,
				"Allowing packet, invalid P_Key 0x%x from %s with TID ["
				FMT_U64 "] on request with MClass: 0x%02x, Method: 0x%02x, AttrID: 0x%04x",
				in_mad->addrInfo.pkey, nodeString, in_mad->base.tid, 
				in_mad->base.mclass, in_mad->base.method, in_mad->base.aid);
		*/
    }
#else
    // PKey Verification
#ifdef __VXWORKS__
	// Currently for the ESM, the PKey of SMI packets is not migrated up the
	// IbAccess stack.
	// Technically, SMI packets that do not have 0xffff/0x7fff (M_PKey/m_PKey)
	// will never make it past the SMI in the switch; therefore the SM will not
	// receive packets with invalid PKeys.  So, just verify the PKey of outbound
	// packets. 
    if (out_mad->addrInfo.pkey != STL_DEFAULT_FM_PKEY) {
#else
    if (out_mad->addrInfo.pkey != STL_DEFAULT_FM_PKEY
        || (in_mad->addrInfo.pkey != STL_DEFAULT_FM_PKEY && in_mad->addrInfo.pkey != STL_DEFAULT_CLIENT_PKEY)) {
#endif

		if (out_mad->base.mclass == MAD_CV_SUBN_DR) {
			DRStlSmp_t *in_dr = (DRStlSmp_t *)in_mad->data;
			uint8_t hops = MIN(in_mad->base.hopCount, IBA_MAX_PATHSIZE);
			uint8_t path[hops + 1];
			path[0] = hops;
			memcpy(path + 1, in_dr->InitPath + 1, hops);
			smGetNodeString(path, in_dr->DrSLID, NULL, NULL, nodeString, NODE_STRING_MAX_LEN);
		} else {
			smGetNodeString(NULL, in_mad->addrInfo.slid, NULL, NULL, nodeString, NODE_STRING_MAX_LEN);
		}

        IB_LOG_WARN_FMT(__func__,
                        "Dropping packet, invalid P_Key 0x%x from %s with TID ["
                        FMT_U64 "] on request with MClass: 0x%02x, Method: 0x%02x, AttrID: 0x%04x",
                        in_mad->addrInfo.pkey, nodeString, in_mad->base.tid, 
                        in_mad->base.mclass, in_mad->base.method, in_mad->base.aid);
        status = VSTATUS_TIMEOUT;
    }
#endif  /* WORKAROUND */

	return status;
}

/**
	@param reqLength Request length.  Determines how much data is copied from @c buffer into the request MAD payload.
	@param bufferLength [in, cannot be NULL] On input, amount of space available in @c buffer for the response.
*/
Status_t
sm_send_stl_request_impl(SmMaiHandle_t *fd, uint32_t method, uint32_t aid,
						 uint32_t amod, SmpAddr_t * addr,
						 uint32_t reqLength, uint8_t * buffer, uint32_t * bufferLength,
						 uint32_t howToHandleReply, uint64_t mkey,
						 cntxt_callback_t cntxt_cb, void *cntxt_data,
						 uint32_t * madStatus)
{
	int i;
	uint64_t tid;
	uint32_t datalen;
	Filter_t filter;
	Filter_t filter2;
	Status_t status = 0, rc = 0;
	Mai_t in_mad;
	Mai_t out_mad;
	cntxt_entry_t *madcntxt = NULL;
	uint64_t timesent = 0, timercvd = 0, total_timeout = 0, timeout = 0, cumulative_timeout = 0;
	char msgbuf[256] = { 0 };
	char nodeString[NODE_STRING_MAX_LEN];
	Node_t *node = NULL;
	Port_t *port = NULL;
	boolean sendSuccess = TRUE; 


	IB_ENTER(__func__, aid, amod, addr, buffer);

	if (buffer == NULL || bufferLength == NULL) {
		IB_EXIT(__func__,  VSTATUS_ILLPARM);
		return (VSTATUS_ILLPARM);
	}

	memset(&out_mad, 0, sizeof(Mai_t));

	// 
	// Setup the headers.
	// 
	(void) mai_alloc_tid(fd->fdMai, MAD_CV_SUBN_DR, &tid);

	// 
	// initialize MAI MAD header data 
	Mai_Init(&out_mad);
	AddrInfo_Init(&out_mad, addr->slid, addr->dlid, SMI_MAD_SL, STL_DEFAULT_FM_PKEY, MAI_SMI_QP, MAI_SMI_QP, 0x0);

	if (!mkey)
		mkey = sm_config.mkey;

	if (addr->path != NULL) {
		INCREMENT_COUNTER(smCounterDirectRoutePackets);
		if (!SMP_ADDR_IS_LRDR(addr)) {
			DEBUG_ASSERT(addr->path != NULL);
			DRStlMad_Init(&out_mad, method, tid, aid, amod, mkey, addr->path);
		} else {
			DEBUG_ASSERT(addr->slid != STL_LID_PERMISSIVE);
			DEBUG_ASSERT(addr->dlid != STL_LID_PERMISSIVE);
			LRDRStlMad_Init(&out_mad, method, tid, aid, amod, mkey, addr->path, addr->slid);
		}
		datalen = STL_SMP_DR_HDR_LEN;
	} else {
		INCREMENT_COUNTER(smCounterLidRoutedPackets);
		LRStlMad_Init(&out_mad, MAD_CV_SUBN_LR, method, tid, aid, amod, mkey);
		datalen = STL_SMP_LR_HDR_LEN;
	}

	if ((method == MAD_CM_SET) ||
		/* The following attributes also require sending the full request data
		 *  as the data is used by SMA to build a response to the GET request.
		 */
		(method == MAD_CM_GET &&(aid == STL_MCLASS_ATTRIB_ID_SM_INFO)) ||
		(method == MAD_CM_GET &&(aid == STL_MCLASS_ATTRIB_ID_HIER_OVERRIDE)) ||
		(method == MAD_CM_GET &&(aid == STL_MCLASS_ATTRIB_ID_HIER_BCAM_OVERRIDE)) ||
		(method == MAD_CM_GET &&(aid == STL_MCLASS_ATTRIB_ID_HIER_TBL_CONTROL)) ||
		(method == MAD_CM_GET &&(aid == STL_MCLASS_ATTRIB_ID_SWITCH_CONGESTION_EXCHANGE)) ||
		(method == MAD_CM_GET &&(aid == STL_MCLASS_ATTRIB_ID_SWITCH_TELEMETRY_EXCHANGE)) ||
		(method == MAD_CM_GET &&(aid == STL_MCLASS_ATTRIB_ID_BW_ARBITRATION)) ||
		(method == MAD_CM_GET &&(aid == STL_MCLASS_ATTRIB_ID_AGGREGATE))) {
		if (out_mad.base.mclass == MCLASS_SM_DIRECTED_ROUTE) {
			DRStlSmp_t *drp = (DRStlSmp_t *) out_mad.data;
			(void) memcpy((void *) drp->SMPData, (void *) buffer,
						  MIN(reqLength, STL_MAX_PAYLOAD_SMP_DR));
			datalen = MIN(STL_SMP_DR_HDR_LEN + reqLength, STL_MAD_PAYLOAD_SIZE);
		} else {
			LRStlSmp_t *lrp = (LRStlSmp_t *) out_mad.data;
			(void) memcpy((void *) lrp->SMPData, (void *) buffer,
						  MIN(reqLength, STL_MAX_PAYLOAD_SMP_LR));
			datalen = MIN(STL_SMP_LR_HDR_LEN + reqLength, STL_MAD_PAYLOAD_SIZE);
		}
	}

	//make sure datasize is set so packet isn't padded
	out_mad.datasize = datalen;

	if (howToHandleReply == WAIT_FOR_REPLY) {
		// 
		// Set the filter for catching just our reply.
		// 
		SM_Filter_Init(&filter);
		filter.value.bversion = STL_BASE_VERSION;
		filter.value.cversion = STL_SM_CLASS_VERSION;
		filter.value.mclass = MAD_CV_SUBN_LR & 0x7f;	// LR or DR
		filter.value.method = MAD_CM_GET_RESP;
		filter.value.aid = aid;
		filter.value.amod = amod;
		filter.value.tid = tid;

		filter.mask.bversion = 0xff;
		filter.mask.cversion = 0xff;
		filter.mask.mclass = 0x7f;
		filter.mask.method = 0xff;
		filter.mask.aid = 0xffff;
		filter.mask.amod = 0xffffffff;
		filter.mask.tid = 0xffffffffffffffffull;
		MAI_SET_FILTER_NAME(&filter, "sm_send_request");

		status = mai_filter_create(fd->fdMai, &filter, VFILTER_SHARE | VFILTER_PURGE);
		if (status != VSTATUS_OK) {
			IB_LOG_ERRORRC("Can't create filter rc:", status);
			IB_EXIT(__func__, VSTATUS_BAD);
			return (VSTATUS_BAD);
		}
		// 
		// Set the filter for catching just our reply's error.
		// 
		SM_Filter_Init(&filter2);
		filter2.type = MAI_TYPE_ERROR;
		filter2.value.bversion = STL_BASE_VERSION;
		filter2.value.cversion = STL_SM_CLASS_VERSION;
		filter2.value.mclass = MAD_CV_SUBN_LR & 0x7f;	// LR or DR
		filter2.value.method = method;
		filter2.value.aid = aid;
		filter2.value.amod = amod;
		filter2.value.tid = tid;

		filter2.mask.bversion = 0xff;
		filter2.mask.cversion = 0xff;
		filter2.mask.mclass = 0x7f;
		filter2.mask.method = 0xff;
		filter2.mask.aid = 0xffff;
		filter2.mask.amod = 0xffffffff;
		filter2.mask.tid = 0xffffffffffffffffull;
		MAI_SET_FILTER_NAME(&filter2, "sm_send_req_err");

		status = mai_filter_create(fd->fdMai, &filter2, VFILTER_SHARE | VFILTER_PURGE);
		if (status != VSTATUS_OK) {
			(void) mai_filter_delete(fd->fdMai, &filter, VFILTER_SHARE | VFILTER_PURGE);
			IB_LOG_ERRORRC("Can't create filter rc:", status);
			IB_EXIT(__func__, VSTATUS_BAD);
			return (VSTATUS_BAD);
		}
		// 
		// Write out the MAD and wait for the reply.
		// 
		timeout = sm_config.rcv_wait_msec * 1000;	// time to wait for reply - convert from
													// msecs to usecs
		total_timeout = timeout * sm_config.max_retries;
		if(fd->enforceTimeoutLimit)
			total_timeout = sm_popo_scale_timeout(&sm_popo, total_timeout);
		if (total_timeout == 0) {
			status = VSTATUS_TIMEOUT;
			goto skip_send;
		}

		(void) vs_time_get(&timesent);

		i = 0;
		cumulative_timeout = 0;
		do {
			if (i > 0) {
				// printf("retry: tid=0x%lx\n", out_mad.base.tid);
				INCREMENT_COUNTER(smCounterPacketRetransmits);
				/* With stepped retries, there could be excessive log messages, so display them 
				   when not using stepped retries */
				if (smDebugPerf && (sm_config.min_rcv_wait_msec == 0))
					smLogHelper(VS_LOG_INFINI_INFO, __func__, "retrying", aid, tid,
								"retry count", i + 1);
			}
			sm_smInfo.ActCount++;
			INCREMENT_COUNTER(smCounterSmPacketTransmits);
			if (sm_config.min_rcv_wait_msec) {
				/* PR 110945 - Stepped and randomized retries */
				/* For each attempt, use an increasing multiple of sm_config.min_rcv_wait_msec
				   as the timeout */
				timeout = (i + 1) * sm_config.min_rcv_wait_msec * 1000;	/* sm_config.min_rcv_wait_msec 
																		   is in msecs */
				/* Randomize timeout value within +/- 20% of the timeout */
				timeout = GET_RANDOM((timeout + (timeout / 5)), (timeout - (timeout / 5)));
				/* Make sure this timeout value doesn't cause cumulative_timeout to overshoot
				   the total_timeout */
				/* If it will cause an overshoot, then just use whatever is left from the
				   total_timeout */
				if (((cumulative_timeout + timeout) > total_timeout))
					timeout = total_timeout - cumulative_timeout;
				/* if the timeout left is less than min, set it to the min. This will cause
				   cumulative_timeout to overshoot total_timeout by a bit, but that should be
				   OK */
				if (timeout < sm_config.min_rcv_wait_msec * 1000)
					timeout = sm_config.min_rcv_wait_msec * 1000;
			}

			cumulative_timeout += timeout;
			status = mai_send_stl_timeout(fd->fdMai, &out_mad, &datalen, timeout);

			if (status != VSTATUS_OK) {
				smGetNodeString(addr->path, addr->dlid, node, port, nodeString, NODE_STRING_MAX_LEN);
				IB_LOG_WARN_FMT(__func__, "Error Sending to %s. AID:[%s] TID:[" FMT_U64
						"] Status:[%s (0x%08x)]", nodeString, sm_getAttributeIdText(aid),tid, 
						sm_getMadStatusText(out_mad.base.status), out_mad.base.status);
				sendSuccess = FALSE;
				break;
			}
			memset((char *) &in_mad, 0, sizeof(in_mad));
#ifdef IB_STACK_OPENIB
			// expect packet or timeout from openib, 1 sec timeout is safety net
			status = mai_recv(fd->fdMai, &in_mad, timeout + VTIMER_1S);
#else
			status = mai_recv(fd->fdMai, &in_mad, timeout);
#endif
			// If the mad was an error, actually time it out
			if ((status == VSTATUS_OK) && (in_mad.type == MAI_TYPE_ERROR)) {
				status = VSTATUS_TIMEOUT;
			}

			if (status == VSTATUS_OK) {
				status = sm_validate_incoming_mad(&out_mad, &in_mad);
			}

			if (status == VSTATUS_OK) {
				if (in_mad.type != MAI_TYPE_ERROR) {
					INCREMENT_COUNTER(smCounterRxGetResp);
					INCREMENT_MAD_STATUS_COUNTERS(&in_mad);
					break;
				} else {
					// printf("error: tid=0x%lx\n", out_mad.base.tid);
					status = VSTATUS_TIMEOUT;	// for use outside loop
				}
			} else if (status != VSTATUS_TIMEOUT) {
				smLogHelper(VS_LOG_WARN, __func__, "Receive failed for", aid, tid,
							"status", status);
				break;
			}
			i++;
		}
		while (cumulative_timeout < total_timeout);

		(void) vs_time_get(&timercvd);

skip_send:
		if (status == VSTATUS_TIMEOUT) {
			if (smDebugPerf) {
				smGetNodeString(addr->path, addr->dlid, node, port, nodeString, NODE_STRING_MAX_LEN);
				IB_LOG_INFINI_INFO_FMT(__func__, "Timed out/Retries exhausted sending to %s. AID:[%s] AMOD:[0x%x] TID:["FMT_U64
						"] Status:[%s (0x%08x)]", nodeString, sm_getAttributeIdText(aid), amod, tid,
						sm_getMadStatusText(out_mad.base.status), out_mad.base.status);
			}
			INCREMENT_COUNTER(smCounterSmTxRetriesExhausted);
			if(fd->enforceTimeoutLimit)
				sm_popo_report_timeout(&sm_popo, MAX(0, timercvd - timesent));
		} else {
			/* With stepped retries, there could be excessive log messages, so display them
			   when not using stepped retries */
			if (smDebugPerf && (sendSuccess==TRUE) && (sm_config.min_rcv_wait_msec == 0)) {
				i = (int) (timercvd - timesent);
				if (i > 10000) {
					if (addr->path != NULL) {
						rc = snprintf(msgbuf, 256,
								"sm_send_request: Response to AID[0x%x] '%s' took > %d msecs (%d usecs); path=",
								(int) aid, sm_getAttributeIdText(aid), (i / 1000),
								(int) (in_mad.intime ? (in_mad.intime - timesent) : 0));
						for (i = 1; i <= (int) addr->path[0] && rc < 256; i++) {
							rc += snprintf(msgbuf + rc, 256 - rc, "%2d ", addr->path[i]);
						}
						if(rc < 256)
							snprintf(msgbuf + rc, 256 - rc, " TID: 0x%"CS64"x", out_mad.base.tid);
						IB_LOG_INFO_FMT(__func__, "%s", msgbuf);
					}
				}
			}
		}

		// Delete the filter.
		rc = mai_filter_delete(fd->fdMai, &filter2, VFILTER_SHARE | VFILTER_PURGE);
		if (rc != VSTATUS_OK) {
			(void) mai_filter_delete(fd->fdMai, &filter, VFILTER_SHARE | VFILTER_PURGE);
			IB_LOG_ERRORRC("Can't delete filter, rc:", rc);
			IB_EXIT(__func__, VSTATUS_BAD);
			return VSTATUS_BAD;
		}
		rc = mai_filter_delete(fd->fdMai, &filter, VFILTER_SHARE | VFILTER_PURGE);
		if (rc != VSTATUS_OK) {
			IB_LOG_ERRORRC("Can't delete filter, rc:", rc);
			IB_EXIT(__func__, VSTATUS_BAD);
			return VSTATUS_BAD;
		}
		// Check the status of the receive.
		if (status != VSTATUS_OK) {	// JSY - need to print status and path
			IB_EXIT(__func__, status);
			return status;
		}

		// MAD datasize is the size of the data plus mad and smp header info.
		// It may also include pad to 256 bytes with older style MAD pkts.
		// Also, it appears that actual data is padded to 8 bytes in some cases,
		// but not in others.  
		if (in_mad.base.mclass == MCLASS_SM_DIRECTED_ROUTE) {
			datalen = in_mad.datasize - STL_SMP_DR_HDR_LEN;
			if (datalen < *bufferLength) {
				// returned data smaller than expected
				memset(buffer, 0, *bufferLength);
			}
			DRStlSmp_t *drp = (DRStlSmp_t *) in_mad.data;
			(void) memcpy((void *) buffer, (void *) drp->SMPData, MIN(*bufferLength, datalen));
		} else {
			datalen = in_mad.datasize - STL_SMP_LR_HDR_LEN;
			if (datalen < *bufferLength) {
				// returned data smaller than expected
				memset(buffer, 0, *bufferLength);
			}

			LRStlSmp_t *lrp = (LRStlSmp_t *) in_mad.data;
			(void) memcpy((void *) buffer, (void *) lrp->SMPData, MIN(*bufferLength, datalen));
		}

// FIXME: cjking - Temporary patch to stop flooding console with this warning message.
// The padding length calculation is problematic for most attribute requests.
#if 0
		// 16B corner case: if the expected size is on flit (8 byte) boundary
		// the received size is 3 bytes extra (due to ICRC 4 bytes + LT byte).
		if (*bufferLength%8 == 0) {
			datalen -= 3;
		}
		// Log an error if the expected size does not match the received size.
		// Account for padding of the payload.
		uint32_t padRxLen = (datalen+7)&~0x7;
		uint32_t padExpLen = (*bufferLength+7)&~0x7;
		// We don't do this sanity check for SM_INFO due to problems with how its smaller
		// size is padded by stl_mai_to_wire(), and it will be always be padded more than this
		// calculation expects.
		if ((padRxLen != padExpLen) && (aid != STL_MCLASS_ATTRIB_ID_SM_INFO)) {	
			smGetNodeString(path, dlid, node, port, nodeString, NODE_STRING_MAX_LEN);	
			IB_LOG_WARN_FMT(__func__, "Unexpected Size MAD (datasize=%d) Received from %s. DataRx(%d), DataExp(%d), AID:%s(0x%x) Method:%02d  TID:" FMT_U64 " ",
					in_mad.datasize, nodeString, padRxLen, padExpLen, sm_getAttributeIdText(aid), aid, method, tid);
		}
#endif

		// Save off status for caller's use.
		if (madStatus != NULL)
			*madStatus = in_mad.base.status & MAD_STATUS_MASK;

		// If status is OK, then we need to check the status field in the MAD
		if (in_mad.base.status & MAD_STATUS_MASK) {
			smGetNodeString(addr->path, addr->dlid, node, port, nodeString, NODE_STRING_MAX_LEN);
			uint32_t sev = VS_LOG_WARN;
			if (aid == STL_MCLASS_ATTRIB_ID_PORT_INFO) {
				//PR: 128885 - Lower message severity to 'Info' when 'Bad MAD Status' occurs due to criteria below.	
				STL_PORT_STATES portStates = ((STL_PORT_INFO *)buffer)->PortStates;
				portStates.AsReg32 = ntoh32(portStates.AsReg32);
				if ((portStates.s.PortState == IB_PORT_ARMED) && (portStates.s.NeighborNormal == 0))
					sev = VS_LOG_INFO;
			}
			cs_log(sev, __func__,
				"Bad MAD status received from %s. TID:[" FMT_U64"] MAD Status:[%s](0x%08x) AID:%s(0x%x) Method:%02d",
				nodeString, tid, sm_getMadStatusText(in_mad.base.status), in_mad.base.status, sm_getAttributeIdText(aid), aid, method);
			IB_EXIT(__func__, in_mad.base.status);
			return VSTATUS_BAD;
		}
		IB_EXIT(__func__, status);
		return status;
	} else {
		// for async, caller already has lock
		// sending request asynchronous of reply receipt
		// get a context for this report mad
		total_timeout = sm_async_send_rcv_cntxt.totalTimeout;
		if(fd->enforceTimeoutLimit)
			total_timeout = sm_popo_scale_timeout(&sm_popo, total_timeout);
		if (total_timeout == 0) {
			if(cntxt_cb)
				cntxt_cb(NULL, VSTATUS_TIMEOUT, cntxt_data, NULL);
			return VSTATUS_TIMEOUT;
		}

		if ((madcntxt = cs_cntxt_get_nolock(&out_mad, &sm_async_send_rcv_cntxt, FALSE)) == NULL) {
			// could not get a context, this should not happen, discard packet
			IB_LOG_ERROR0("Error allocating an SM async send/rcv context");
			if (cntxt_cb && cntxt_data)
				cntxt_cb(NULL, VSTATUS_BAD, cntxt_data, NULL);
			return VSTATUS_BAD;
		} else {
			cs_cntxt_set_callback(madcntxt, cntxt_cb, cntxt_data);
			madcntxt->totalTimeout = total_timeout;
			// send request out
			// if (smDebugPerf) {
			// smLogHelper(VS_LOG_WARN, "sm_send_request", "async SM send/rcv", aid, tid,
			// "cntx->index", (int)madcntxt->index);
			// }
			if (howToHandleReply == WANT_REPLY_ON_QUEUE) {
				// tell topology_rcv that response is wanted on queue
				madcntxt->senderWantsResponse = 1;
			}
			if ((status =
				 cs_cntxt_send_mad_nolock(madcntxt, &sm_async_send_rcv_cntxt)) != VSTATUS_OK) {
				// cs_cntxt_age will timeout the request and retry it later
				smLogHelper(VS_LOG_WARN, __func__, "async SM send/rcv error", aid, tid,
							"status", status);
			}
			// increment Sm activity count
			sm_smInfo.ActCount++;
			return status;
		}
	}
}


Status_t
sm_send_stl_request(SmMaiHandle_t *fd, uint32_t method, uint32_t aid, uint32_t amod, SmpAddr_t * addr,
	uint8_t * buffer, uint32_t * bufferLength, uint64_t mkey, uint32_t * madStatus)
{
	uint32_t reqLength = (bufferLength ? *bufferLength : 0);
	// send the request and wait for a response
	return sm_send_stl_request_impl(
		fd, method, aid, amod, addr, reqLength, buffer, bufferLength,
		WAIT_FOR_REPLY, mkey, NULL, NULL, madStatus);
}

Status_t
sm_send_stl_request_async_dispatch(SmMaiHandle_t *fd, uint32_t method, uint32_t aid, uint32_t amod,
	SmpAddr_t * addr, uint8_t * buffer, uint32_t * bufferLength, uint64_t mkey, Node_t * nodep,
	sm_dispatch_t * disp, cntxt_callback_t callback, void * callbackContext)
{
	return sm_send_stl_request_async_dispatch_ex(fd, method, aid, amod, addr, buffer,
		bufferLength, mkey, nodep, disp, callback, callbackContext, FALSE);
}

/*
 * As sm_send_stl_request_async_dispatch(), but skipCallbackIfStale selects
 * whether the callback is suppressed when the response arrives after the
 * dispatcher's sweep passcount has advanced (see sm_dispatch_send_params_t).
 */
Status_t
sm_send_stl_request_async_dispatch_ex(SmMaiHandle_t *fd, uint32_t method, uint32_t aid, uint32_t amod,
	SmpAddr_t * addr, uint8_t * buffer, uint32_t * bufferLength, uint64_t mkey, Node_t * nodep,
	sm_dispatch_t * disp, cntxt_callback_t callback, void * callbackContext,
	boolean skipCallbackIfStale)
{
	Status_t status;
	sm_dispatch_req_t *req;
	sm_dispatch_send_params_t sendParams;

	sendParams.fd = fd;
	sendParams.method = method;
	sendParams.aid = aid;
	sendParams.amod = amod;
	sendParams.path = addr->path;
	sendParams.slid = addr->slid;
	sendParams.dlid = addr->dlid;
	sendParams.mkey = mkey;
	sendParams.bversion = STL_BASE_VERSION;
	sendParams.bufferLength = (bufferLength ? *bufferLength: 0);

	sendParams.callback = callback;
	sendParams.callbackContext = callbackContext;
	sendParams.skipCallbackIfStale = skipCallbackIfStale;

	uint32_t bytes = MIN(sizeof(sendParams.buffer), sendParams.bufferLength);
	if (bytes && buffer) {
		memcpy((void *)sendParams.buffer, (void *)buffer, bytes);
	}

	status = sm_dispatch_new_req(disp, &sendParams, nodep, &req);
	if (status != VSTATUS_OK) {
		IB_LOG_WARNRC("failed to create dispatch request, rc:",
					  status);
		return status;
	}

	sm_dispatch_enqueue(req);

	return VSTATUS_OK;
}

//----------------------------------------------------------------------------//

Status_t
sm_get_stl_attribute(SmMaiHandle_t *fd, uint32_t aid, uint32_t amod, SmpAddr_t * addr,
	uint8_t * buffer, uint32_t * bufferLength)
{
	Status_t status;

	IB_ENTER(__func__, aid, amod, addr, buffer);
	status = sm_send_stl_request(fd, MAD_CM_GET, aid, amod, addr, buffer, bufferLength, 0, NULL);
	IB_EXIT(__func__, status);
	return (status);
}

Status_t
sm_set_stl_attribute(SmMaiHandle_t *fd, uint32_t aid, uint32_t amod, SmpAddr_t * addr,
	uint8_t * buffer, uint32_t * bufferLength, uint64_t mkey)
{
	Status_t status;

	IB_ENTER(__func__, aid, amod, addr, buffer);
	status = sm_send_stl_request(fd, MAD_CM_SET, aid, amod, addr, buffer, bufferLength, mkey, NULL);
	IB_EXIT(__func__, status);
	return (status);
}

Status_t
sm_set_stl_attribute_mad_status(SmMaiHandle_t *fd, uint32_t aid, uint32_t amod, SmpAddr_t * addr,
	uint8_t * buffer, uint32_t * bufferLength, uint64_t mkey, uint32_t * madStatus)
{
	Status_t status;

	IB_ENTER(__func__, aid, amod, addr, buffer);
	status = sm_send_stl_request(fd, MAD_CM_SET, aid, amod, addr, buffer, bufferLength, mkey, madStatus);
	IB_EXIT(__func__, status);
	return (status);
}

Status_t
sm_get_stl_attribute_async_dispatch(SmMaiHandle_t  *fd, uint32_t aid, uint32_t amod, SmpAddr_t *addr,
	uint8_t * buffer, uint32_t * bufferLength, Node_t * nodep, sm_dispatch_t * disp,
	cntxt_callback_t callback, void * callbackContext)
{
	Status_t status;

	IB_ENTER(__func__, aid, amod, addr, buffer);
	status = sm_send_stl_request_async_dispatch(fd, MAD_CM_GET, aid, amod, addr,
		buffer, bufferLength, 0, nodep, disp, callback, callbackContext);
	IB_EXIT(__func__, status);
	return (status);
}
Status_t
sm_set_stl_attribute_async_dispatch(SmMaiHandle_t *fd, uint32_t aid, uint32_t amod, SmpAddr_t *addr,
	uint8_t * buffer, uint32_t * bufferLength, uint64_t mkey, Node_t * nodep, sm_dispatch_t * disp,
	cntxt_callback_t callback, void * callbackContext)
{
	Status_t status;

	IB_ENTER(__func__, aid, amod, addr, buffer);
	status = sm_send_stl_request_async_dispatch(fd, MAD_CM_SET, aid, amod, addr,
		buffer, bufferLength, mkey, nodep, disp, callback, callbackContext);
	IB_EXIT(__func__, status);
	return (status);
}

/* Attempts to find a port's peer information from the old topology. It then checks
   this info against use definable timers to verify if the cache is valid. */
void sm_get_nonresp_cache_node_port(Node_t * cnp, Port_t * cpp, Node_t ** nodep, Port_t ** portp)
{
	Node_t *cache_nodep = NULL;
	Port_t *cache_portp = NULL;

	if (!(cnp && cpp)) {
		return;
	}

	if (topology_passcount &&
		(cache_portp = sm_find_port_peer(&old_topology, cnp->nodeInfo.NodeGUID, cpp->index)) &&
		(cache_nodep = sm_find_port_node(&old_topology, cache_portp))) {
		if (cache_nodep->nodeInfo.NodeType == NI_TYPE_CA) {
			if (sm_popo_use_cache_nonresp(&sm_popo, cache_nodep)) {
				*nodep = cache_nodep;
				*portp = cache_portp;
			}
		}
	}
}

int
sm_find_cached_node_port(Node_t * cnp, Port_t* cpp, Node_t ** nodep, Port_t ** portp) {
	Node_t *cache_nodep = NULL;
	Port_t *cache_portp = NULL;

	if(!(sm_config.use_cached_node_data || sm_config.use_cached_hfi_node_data)) {
		return 0;
	}

	if (!(cnp && cpp)) {
		return 0;
	}

	if(topology_passcount &&
		(cache_nodep = sm_find_guid(&old_topology, cnp->nodeInfo.NodeGUID)) &&
		(cache_portp = sm_find_node_port(&old_topology, cache_nodep, cpp->index))) {
		*nodep = cache_nodep;
		*portp = cache_portp;
		return 1;
	}

	return 0;
}

int
sm_find_cached_neighbor(Node_t * cnp, Port_t * cpp, Node_t ** nodep, Port_t ** portp)
{
	Node_t *cache_nodep = NULL;
	Port_t *cache_portp = NULL;

	if(!(sm_config.use_cached_node_data || sm_config.use_cached_hfi_node_data)) {
		return 0;
	}

	if (!(cnp && cpp)) {
		return 0;
	}

	if (topology_passcount &&
		(cache_portp = sm_find_port_peer(&old_topology, cnp->nodeInfo.NodeGUID, cpp->index)) &&
		(cache_nodep = sm_find_port_node(&old_topology, cache_portp))) {
		if (!cache_nodep->nodeDescChgTrap) {
			*nodep = cache_nodep;
			*portp = cache_portp;
			return 1;
		}
		else {
			// Invalidate the cache. Node would re-queried, Cache would be updated.
			// Reset the flag.
			cache_nodep->nodeDescChgTrap = 0;
		}
	}
	return 0;
}

//----------------------------------------------------------------------------//

Status_t
sm_mark_new_endnode(Node_t * nodep)
{
	while (new_endnodesInUse.nbits_m <= nodep->index) {
		if (!bitset_resize(&new_endnodesInUse, new_endnodesInUse.nbits_m + SM_NODE_NUM))
			return VSTATUS_BAD;
	}

	bitset_set(&new_endnodesInUse, nodep->index);

	return VSTATUS_OK;
}

uint32_t
sm_Node_release_pgft(Node_t * node)
{
	if (node->pgft) {
		vs_pool_free(&sm_pool, node->pgft);
		node->pgft = NULL;
		node->pgftSize = 0;
	}
	return 0;
}

size_t
sm_Node_get_pgft_size(const Node_t * node)
{
	return (size_t)(node->pgftSize);
}

size_t
sm_Node_compute_pgft_size(const Node_t * node)
{
	// The PGFT is generally the same length as the LFT, but
	// capped at PortGroupFDBCap (earlier gen1 FM hardcoded at 8K).
	uint32 pgftCap = node->switchInfo.PortGroupFDBCap ? node->switchInfo.PortGroupFDBCap :
						DEFAULT_MAX_PGFT_BLOCK_NUM * NUM_PGFT_ELEMENTS_BLOCK;
	
	if (node->switchInfo.LinearFDBTop < pgftCap) pgftCap = node->switchInfo.LinearFDBTop+1;
	return ROUNDUP(pgftCap, NUM_PGFT_ELEMENTS_BLOCK);
}

const PORT *
sm_Node_get_pgft(const Node_t * node)
{
	return node->pgft;
}

PORT *
sm_Node_get_pgft_wr(Node_t * node)
{
	if (!node->switchInfo.CapabilityMask.s.IsAdaptiveRoutingSupported)
		return NULL;

	size_t pgftLen = sm_Node_compute_pgft_size(node);
	if (!node->pgft) {
		Status_t s = vs_pool_alloc(&sm_pool, pgftLen, (void *) &node->pgft);
		if (s == VSTATUS_OK) {
			memset((void *) node->pgft, 0xFF, pgftLen);
			node->pgftSize = (uint32_t) pgftLen;
		}
	}
	else if (node->pgftSize < pgftLen) {
		PORT * newPgft = NULL;
		Status_t s = vs_pool_alloc(&sm_pool, pgftLen, (void *)&newPgft);
		if (s != VSTATUS_OK) {
			if (!newPgft)
				vs_pool_free(&sm_pool, newPgft);
			return NULL;
		}
		memcpy(newPgft, node->pgft, node->pgftSize);
		memset(newPgft + node->pgftSize, 0xFF, pgftLen - node->pgftSize);
		vs_pool_free(&sm_pool, node->pgft);
		node->pgft = newPgft;
		node->pgftSize = pgftLen;
	}

	return node->pgft;
}

PORT *
sm_Node_copy_pgft(Node_t * dest, const Node_t * src)
{
	if (!src->pgft)
		return dest->pgft;

	if (dest->pgft && sm_Node_get_pgft_size(dest) < sm_Node_get_pgft_size(src)) {
		sm_Node_release_pgft(dest);
	}

	if (!dest->pgft) {
		Status_t s = vs_pool_alloc(&sm_pool, sm_Node_get_pgft_size(src), (void *) &dest->pgft);

		if (s != VSTATUS_OK)
			return NULL;
		dest->pgftSize = sm_Node_get_pgft_size(src);
	}

	if (dest->pgft) {
		memcpy((void *) dest->pgft, src->pgft, sm_Node_get_pgft_size(dest));
		dest->pgftSize = src->pgftSize;
	}

	return dest->pgft;
}

void
sm_Node_invalidate_pgs(Node_t * node)
{
	if (node->nodeInfo.NodeType != NI_TYPE_SWITCH)
		return;

	if (node->pgt) {
		memset(node->pgt, 0, node->switchInfo.PortGroupTop * sizeof(STL_PORTMASK));
		node->switchInfo.PortGroupTop = node->pgtLen = 0;
	}

	if (node->pgft) {
		memset(node->pgft, 0xFF, node->pgftSize * sizeof(node->pgft[0]));
	}
}

/*
 * Find the node has description as "name"
*/
Node_t *
sm_find_node_by_name(Topology_t * topop, char *name)
{
	cl_map_item_t 	*cl_map_item;
	cl_qmap_t	*cl_map;
	Node_t		*nodep;

	IB_ENTER(__func__, topop, name, 0, 0);

	cl_map = topop->nodeMap;

	if (!cl_map) {
		IB_EXIT(__func__, NULL);
		return (NULL);
	}

	for (cl_map_item = cl_qmap_head(cl_map); cl_map_item != cl_qmap_end(cl_map);
			cl_map_item = cl_qmap_next(cl_map_item)) {
		nodep = (Node_t *) cl_qmap_obj((const cl_map_obj_t * const) cl_map_item);
		if (!strcmp(name, sm_nodeDescString(nodep))) {
				IB_EXIT(__func__, cl_map_item);
				return nodep;
		}
	}
	IB_EXIT(__func__, NULL);
	return (NULL);
}

/*
 * the input guid must be a node guid since this is looking in the node map
*/
Node_t *
sm_find_guid(Topology_t * topop, uint64_t guid)
{
	cl_map_item_t *pItem;

	IB_ENTER(__func__, topop, &guid, 0, 0);

#ifdef TRACK_SEARCHES
	sm_node_guid_cnt++;
#endif

	if (topop->nodeMap
		&& ((pItem = cl_qmap_get(topop->nodeMap, guid)) != cl_qmap_end(topop->nodeMap))) {
		IB_EXIT(__func__, pItem);
		return (Node_t *) cl_qmap_obj((const cl_map_obj_t * const) pItem);
	}

	IB_EXIT(__func__, NULL);
	return (NULL);
}

Node_t *
sm_find_quarantined_guid(Topology_t * topop, uint64_t guid)
{
	cl_map_item_t *pItem;

	IB_ENTER(__func__, topop, &guid, 0, 0);

#ifdef TRACK_SEARCHES
	sm_node_guid_cnt++;
#endif

	if (topop->quarantinedNodeMap
		&& ((pItem = cl_qmap_get(topop->quarantinedNodeMap, guid)) !=
			cl_qmap_end(topop->quarantinedNodeMap))) {
		IB_EXIT(__func__, pItem);
		return (Node_t *) cl_qmap_obj((const cl_map_obj_t * const) pItem);
	}

	IB_EXIT(__func__, NULL);
	return (NULL);
}

void
sm_print_node_item(IN cl_map_item_t * const p_map_item, IN void *context)
{
	printf("Node: Key: " FMT_U64 "\n", p_map_item->key);
	return;
}


void
sm_dump_node_map(Topology_t * topop)
{
	cl_qmap_apply_func(topop->nodeMap, sm_print_node_item, NULL);
}


/*
 * the input guid must be a node guid since this is looking in the node map
*/
Node_t *
sm_find_next_guid(Topology_t * topop, uint64_t guid)
{
	cl_map_item_t *pItem;

	IB_ENTER(__func__, topop, &guid, 0, 0);

#ifdef TRACK_SEARCHES
	sm_node_guid_cnt++;
#endif

	if ((pItem = cl_qmap_get_next(topop->nodeMap, guid)) != cl_qmap_end(topop->nodeMap)) {
		/* FIXME: Should never happen. but there must be a bug in the qmap code */
		if (pItem->key == guid) {
			IB_EXIT(__func__, pItem);
			return NULL;
		}
		IB_EXIT(__func__, pItem);
		return (Node_t *) cl_qmap_obj((const cl_map_obj_t * const) pItem);
	}

	IB_EXIT(__func__, NULL);
	return (NULL);
}


Node_t *
sm_find_node(Topology_t * topop, int32_t nodeno)
{
	cl_map_item_t *pItem;

	IB_ENTER(__func__, topop, nodeno, 0, 0);

#ifdef TRACK_SEARCHES
	sm_node_id_cnt++;
#endif

	if (nodeno < 0)
		return NULL;
	if (topop->nodeArray != NULL && nodeno < topop->num_nodes) {
		if (topop->nodeArray[nodeno] != NULL) {
		return topop->nodeArray[nodeno];
		}
		if (topop->nodeIdMap != NULL) {
			if ((pItem = cl_qmap_get(topop->nodeIdMap, (uint64_t) nodeno)) !=
 					cl_qmap_end(topop->nodeIdMap)) {
				IB_EXIT(__func__, pItem);
				return (Node_t *) cl_qmap_obj((const cl_map_obj_t * const) pItem);
			}
		}
		IB_EXIT(__func__, NULL);
		return NULL;
	}
	if (topop->nodeIdMap == NULL)
		return NULL;
	if ((pItem =
		 cl_qmap_get(topop->nodeIdMap, (uint64_t) nodeno)) != cl_qmap_end(topop->nodeIdMap)) {
		IB_EXIT(__func__, pItem);
		return (Node_t *) cl_qmap_obj((const cl_map_obj_t * const) pItem);
	}

	IB_EXIT(__func__, NULL);
	return (NULL);
}


Node_t *
sm_find_node_by_path(Topology_t * topop, Node_t * head, uint8_t * path)
{
	uint8_t pathIndex;
        Node_t *node_ptr;
        
	IB_ENTER(__func__, topop, path, 0, 0);

#ifdef TRACK_SEARCHES
	sm_node_id_cnt++;
#endif

	if ( (!path) || (path[0]>IBA_MAX_PATHSIZE) ) {
                IB_EXIT(__func__, NULL);
		return NULL;
	}
       
	node_ptr = head ? head : topop->node_head;

	if (!node_ptr) {
		IB_EXIT(__func__, NULL);
		return NULL;
	}

	for (pathIndex=1; pathIndex<=path[0]; pathIndex++) {
		Port_t * portp = sm_get_port(node_ptr, path[pathIndex]);
		if (!portp) {
			IB_EXIT(__func__, NULL);
			return NULL;
		}
		node_ptr = sm_find_node(topop, portp->nodeno);
		if (!node_ptr) {
			IB_EXIT(__func__, NULL);
			return NULL;
		}
	}

	IB_EXIT(__func__, node_ptr);
	return (node_ptr);
}


Node_t *
sm_find_switch(Topology_t * topop, uint16_t swIdx)
{
	Node_t *nodep;

	IB_ENTER(__func__, topop, swIdx, 0, 0);

#ifdef TRACK_SEARCHES
	sm_switch_id_cnt++;
#endif

	for_all_switch_nodes(topop, nodep) {
		if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH && nodep->swIdx == swIdx) {
			IB_EXIT(__func__, swIdx);
			return nodep;
		}
	}

	IB_EXIT(__func__, nodep);
	return NULL;
}


Node_t *
sm_find_port_node(Topology_t * topop, Port_t * portp)
{
	uint32_t portno;
	Node_t *nodep;
	Port_t *nPortp;

	IB_ENTER(__func__, topop, portp, 0, 0);

#ifdef TRACK_SEARCHES
	sm_port_node_cnt++;
#endif
	if (portp == NULL) {
		IB_EXIT(__func__, NULL);
		return (NULL);
	}

	if (sm_valid_port(portp) && portp->portData->nodePtr) {
		return (Node_t *) portp->portData->nodePtr;
	}

	portno = portp->index;

	for_all_nodes(topop, nodep) {
		if (nodep->nodeInfo.NumPorts >= portno) {
			if ((nPortp = sm_get_port(nodep, portno)) && nPortp == portp) {
				IB_EXIT(__func__, nodep);
				return (nodep);
			}
		}
	}


	IB_EXIT(__func__, nodep);
	return (NULL);
}

Port_t *
sm_find_port(Topology_t * topop, int32_t nodeno, int32_t portno)
{
	Node_t *nodep;
	Port_t *portp;

	IB_ENTER(__func__, topop, nodeno, portno, 0);

#ifdef TRACK_SEARCHES
	sm_np_id_cnt++;
#endif

	nodep = sm_find_node(topop, nodeno);
	if (nodep && portno >= 0 && (int32_t) nodep->nodeInfo.NumPorts >= portno) {
		portp = sm_get_port(nodep, portno);
		IB_EXIT(__func__, portp);
		return (portp);
	}

	IB_EXIT(__func__, NULL);
	return (NULL);
}

Port_t *
sm_find_node_port(Topology_t * topop, Node_t * nodep, int32_t portno)
{
	Port_t *portp;

	IB_ENTER(__func__, topop, nodep, portno, 0);

#ifdef TRACK_SEARCHES
	sm_np_id_cnt++;
#endif

	if (nodep && portno >= 0) {
		if ((int32_t) nodep->nodeInfo.NumPorts >= portno) {
			portp = sm_get_port(nodep, portno);
			IB_EXIT(__func__, portp);
			return (portp);
		} else {
			IB_EXIT(__func__, NULL);
			return (NULL);
		}
	}

	IB_EXIT(__func__, NULL);
	return (NULL);
}

/*
 * return the port only if it's in active state
 */
Port_t *
sm_find_active_port_guid(Topology_t * topop, uint64_t guid)
{
	Port_t *portp = NULL;

	if ((portp = sm_find_port_guid(topop, guid)) && portp->state >= IB_PORT_ARMED)
		return portp;
	return NULL;
}

Port_t *
sm_find_port_guid(Topology_t * topop, uint64_t guid)
{
	cl_map_item_t *pItem;

	IB_ENTER(__func__, topop, &guid, 0, 0);

#ifdef TRACK_SEARCHES
	sm_port_guid_cnt++;
#endif

	if (topop->portMap
		&& ((pItem = cl_qmap_get(topop->portMap, guid)) != cl_qmap_end(topop->portMap))) {
		IB_EXIT(__func__, pItem);
		return (Port_t *) cl_qmap_obj((const cl_map_obj_t * const) pItem);
	}

	IB_EXIT(__func__, NULL);
	return (NULL);
}

VPort_t *
sm_find_vport_guid(Topology_t * topop, uint64_t guid)
{
	cl_map_item_t *pItem;

	IB_ENTER(__func__, topop, &guid, 0, 0);

	if (topop && topop->vportMap &&
		((pItem = cl_qmap_get(topop->vportMap, guid)) !=
		cl_qmap_end(topop->vportMap))) {
		IB_EXIT(__func__, pItem);
		return (VPort_t *)cl_qmap_obj((const cl_map_obj_t * const)pItem);
	}

	IB_EXIT(__func__, NULL);
	return NULL;
}

VPort_t *
sm_find_vport_lid(Topology_t * topop, STL_LID lid)
{
	VPort_t *vport;

	IB_ENTER(__func__, topop, lid, 0, 0);

	if (!topop || !lidmap || lid < STL_LID_UNICAST_BEGIN ||
		lid > STL_GET_UNICAST_LID_MAX())
		return NULL;

	vport = sm_find_vport_guid(topop, lidmap[lid].guid);
	/*
	 * lidmap is shared and stale VPort entries may survive until the reaper
	 * runs.  IBTA A18.5.2 lookup must not resolve a GUID against a recycled LID.
	 */
	if (vport && vport->lid == lid) {
		IB_EXIT(__func__, vport);
		return vport;
	}

	/*
	 * lidmap[] is shared by every topology and only records the owner GUID of
	 * a VPort LID, so it can miss (cleared slot, recycled slot) while this
	 * topology still holds the VPort.  The topology's own vportMap is
	 * authoritative: scan it for the VPort that currently owns the LID.
	 * VPort0 is not in vportMap (it uses the physical LID), and a VPort that
	 * only shares another VPort's LID (!lidRequired) is a second choice.
	 */
	if (topop->vportMap) {
		VPort_t *sharer = NULL;
		cl_map_item_t *pItem;

		for (pItem = cl_qmap_head(topop->vportMap);
			pItem != cl_qmap_end(topop->vportMap);
			pItem = cl_qmap_next(pItem)) {
			vport = (VPort_t *)cl_qmap_obj((const cl_map_obj_t * const)pItem);
			if (!vport || vport->lid != lid)
				continue;
			if (vport->lidRequired) {
				IB_EXIT(__func__, vport);
				return vport;
			}
			if (!sharer)
				sharer = vport;
		}
		if (sharer) {
			IB_EXIT(__func__, sharer);
			return sharer;
		}
	}

	IB_EXIT(__func__, NULL);
	return NULL;
}

/*
 * These combined resolvers return the physical routing anchor while preserving
 * the VPort identity through vpp.  Callers using old_topology must hold its
 * lock; VPort_t and physPortp are invalid once their topology is released.
 */
Port_t *
sm_find_port_guid_ex(Topology_t * topop, uint64_t guid, int activeOnly,
	VPort_t **vpp)
{
	Port_t *portp;

	if (vpp)
		*vpp = NULL;

	portp = activeOnly ? sm_find_active_port_guid(topop, guid) :
		sm_find_port_guid(topop, guid);
	if (portp)
		return portp;

	{
		VPort_t *vport = sm_find_vport_guid(topop, guid);

		if (vport && vport->physPortp && sm_valid_port(vport->physPortp) &&
			(!activeOnly || sm_vport_state_at_least(vport, IB_PORT_ARMED))) {
			if (vpp)
				*vpp = vport;
			return vport->physPortp;
		}
	}

	return NULL;
}

Port_t *
sm_find_port_lid_ex(Topology_t * topop, STL_LID lid, int activeOnly,
	VPort_t **vpp)
{
	Port_t *portp;

	if (vpp)
		*vpp = NULL;

	portp = activeOnly ? sm_find_active_port_lid(topop, lid) :
		sm_find_port_lid(topop, lid);
	if (portp)
		return portp;

	{
		VPort_t *vport = sm_find_vport_lid(topop, lid);

		if (vport && vport->physPortp && sm_valid_port(vport->physPortp) &&
			(!activeOnly || sm_vport_state_at_least(vport, IB_PORT_ARMED))) {
			if (vpp)
				*vpp = vport;
			return vport->physPortp;
		}
	}

	return NULL;
}

Port_t *
sm_find_node_and_port_lid_ex(Topology_t * topop, STL_LID lid,
	Node_t **nodePtr, VPort_t **vpp)
{
	Port_t *portp;

	if (nodePtr)
		*nodePtr = NULL;
	if (vpp)
		*vpp = NULL;
	if (!nodePtr)
		return NULL;

	portp = sm_find_node_and_port_lid(topop, lid, nodePtr);
	if (portp)
		return portp;

	{
		VPort_t *vport = sm_find_vport_lid(topop, lid);

		if (vport && vport->physPortp && sm_valid_port(vport->physPortp)) {
			*nodePtr = sm_find_port_node(topop, vport->physPortp);
			if (!*nodePtr)
				return NULL;
			if (vpp)
				*vpp = vport;
			return vport->physPortp;
		}
	}

	return NULL;
}

void
sm_endpoint_gid(Port_t *portp, VPort_t *vport, IB_GID *gidOut)
{
	if (!gidOut || !sm_valid_port(portp))
		return;

	if (vport) {
		uint64_t prefix;
		uint64_t guid;

		/* portData->gid uses network byte order, matching physical endpoints. */
		prefix = ntoh64(portp->portData->gidPrefix);
		guid = ntoh64(vport->vnodeInfo.PortGUID);
		memcpy(gidOut->Raw, &prefix, sizeof(prefix));
		memcpy(gidOut->Raw + sizeof(prefix), &guid, sizeof(guid));
		return;
	}

	memcpy(gidOut->Raw, portp->portData->gid, sizeof(*gidOut));
}

STL_PKEY_ELEMENT *
sm_endpoint_pkeys(Port_t *portp, VPort_t *vport)
{
	if (vport)
		return vport->pPKey;

	return sm_valid_port(portp) ? portp->portData->pPKey : NULL;
}

Port_t *
sm_find_port_peer(Topology_t * topop, uint64_t node_guid, int32_t port_no)
{
	Port_t *pPort;
	Node_t *nodep;

	IB_ENTER(__func__, topop, &node_guid, 0, 0);

	if ((nodep = sm_find_guid(topop, node_guid)) != NULL) {
		if ((pPort = sm_find_node_port(topop, nodep, port_no)) != NULL) {
			if (pPort->state == IB_PORT_ACTIVE) {
				return sm_find_port(topop, pPort->nodeno, pPort->portno);
			}
		}
	}

	IB_EXIT(__func__, NULL);
	return (NULL);
}


/*
 * Only return the port if if's active
 */
Port_t *
sm_find_active_port_lid(Topology_t * topop, STL_LID lid)
{
	Port_t *portp = NULL;

	if ((portp = sm_find_port_lid(topop, lid)) && portp->state >= IB_PORT_ARMED)
		return portp;
	return NULL;
}

Port_t *
sm_find_port_lid(Topology_t * topop, STL_LID lid)
{
	STL_LID topLid;
	Node_t *nodep = NULL;
	Port_t *portp = NULL;
	int delta;

	IB_ENTER(__func__, topop, lid, 0, 0);

#ifdef TRACK_SEARCHES
	sm_port_lid_cnt++;
#endif

	if (lid < STL_LID_UNICAST_BEGIN || lid > STL_GET_UNICAST_LID_MAX()) 
		return (NULL);
	/* see if we can find it quickly through lidmap */
	if (topop == &old_topology)
		nodep = lidmap[lid].oldNodep;
	else
		nodep = lidmap[lid].newNodep;

	if (nodep) {
		for_all_end_ports(nodep, portp) {
			if (sm_valid_port(portp)) {
				delta = 1 << sm_get_lid_path_bits(topop, portp->portData->lmc);
				topLid = portp->portData->lid + delta;
				if ((portp->portData->lid <= lid) && (lid < topLid)) {
					IB_EXIT(__func__, portp);
					return (portp);
				}
			}
		}
	}

	/* default brute force search */
	for_all_nodes(topop, nodep) {
		for_all_end_ports(nodep, portp) {
			if (sm_valid_port(portp)) {
				delta = 1 << sm_get_lid_path_bits(topop, portp->portData->lmc);
				topLid = portp->portData->lid + delta;
				if ((portp->portData->lid <= lid) && (lid < topLid)) {
					IB_EXIT(__func__, portp);
					return (portp);
				}
			}
		}
	}

	IB_EXIT(__func__, NULL);
	return (NULL);
}

Port_t *
sm_find_node_and_port_lid(Topology_t * topop, STL_LID lid, Node_t ** nodePtr)
{
	STL_LID topLid;
	Node_t *nodep = NULL;
	Port_t *portp = NULL;
	int delta;

	IB_ENTER(__func__, topop, lid, 0, 0);

#ifdef TRACK_SEARCHES
	sm_np_lid_cnt++;
#endif
	*nodePtr = NULL;

	if (lid < STL_LID_UNICAST_BEGIN || lid > STL_GET_UNICAST_LID_MAX()) 
		return (NULL);
	/* see if we can find it quickly through lidmap (if it exists) */
	if (lidmap) {
		if (topop == &old_topology)
			nodep = lidmap[lid].oldNodep;
		else
			nodep = lidmap[lid].newNodep;
	}

	if (nodep) {
		for_all_end_ports(nodep, portp) {
			if (sm_valid_port(portp)) {
				delta = 1 << sm_get_lid_path_bits(topop, portp->portData->lmc);
				topLid = portp->portData->lid + delta;
				if ((portp->portData->lid <= lid) && (lid < topLid)) {
					*nodePtr = nodep;
					IB_EXIT(__func__, portp);
					return (portp);
				}
			}
		}
	}

	/* default brute force search */
	for_all_nodes(topop, nodep) {
		for_all_end_ports(nodep, portp) {
			if (sm_valid_port(portp)) {
				delta = 1 << sm_get_lid_path_bits(topop, portp->portData->lmc);
				topLid = portp->portData->lid + delta;
				if ((portp->portData->lid <= lid) && (lid < topLid)) {
					*nodePtr = nodep;
					IB_EXIT(__func__, portp);
					return (portp);
				}
			}
		}
	}

	IB_EXIT(__func__, NULL);
	return (NULL);
}

// Returns the node and port on the other side of the input Port_t structure.
//
Port_t *
sm_find_neighbor_node_and_port(Topology_t * topop, Port_t * portp, Node_t ** nodePtr)
{
	Node_t *neighborNodep = NULL;
	Port_t *neighborPortp = NULL;

	IB_ENTER(__func__, topop, portp, 0, 0);

	*nodePtr = NULL;

	neighborNodep = sm_find_node(topop, portp->nodeno);
	if (neighborNodep != NULL) {
		neighborPortp = sm_find_node_port(topop, neighborNodep, portp->portno);
		if (sm_valid_port(neighborPortp)) {
			*nodePtr = neighborNodep;
			IB_EXIT(__func__, neighborPortp);
			return neighborPortp;
		}
	}

	IB_EXIT(__func__, NULL);
	return NULL;
}

// For a given lid and port number, this function returns all of the topology
// data associated with both sides of the link at the referenced port.  To
// provide adequate diagnostic information, it returns both external ports and,
// in the case of switches, the internal port zero (for channel adapters, the
// two will be duplicates).
//
// To make the interface a little less cumbersome, it will skip NULL output
// pointers.
//
Status_t
sm_find_node_and_port_pair_lid(Topology_t * topop, STL_LID lid, uint32_t portIndex,
							   Node_t ** nodePtr, Port_t ** intPortPtr, Port_t ** extPortPtr,
							   Node_t ** neighborNodePtr, Port_t ** neighborIntPortPtr,
							   Port_t ** neighborExtPortPtr)
{
	Node_t *nodep, *neighborNodep;
	Port_t *portp, *extPortp, *neighborPortp, *neighborExtPortp;

	IB_ENTER(__func__, topop, lid, portIndex, 0);

	// grab the node and internal port
	portp = sm_find_node_and_port_lid(&old_topology, lid, &nodep);
	if (nodep != NULL && sm_valid_port(portp)) {
		// grab the external port
		if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {
			extPortp = sm_find_node_port(&old_topology, nodep, portIndex);
		} else {
			extPortp = portp;
		}
		if (sm_valid_port(extPortp)) {
			// grab the neighboring node and external port
			neighborExtPortp =
				sm_find_neighbor_node_and_port(&old_topology, extPortp, &neighborNodep);
			if (sm_valid_port(neighborExtPortp)) {
				// grab the neighboring internal port
				if (neighborNodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {
					neighborPortp = sm_find_node_port(&old_topology, neighborNodep, 0);
				} else {
					neighborPortp = neighborExtPortp;
				}
				if (sm_valid_port(neighborPortp)) {
					if (nodePtr != NULL)
						*nodePtr = nodep;
					if (intPortPtr != NULL)
						*intPortPtr = portp;
					if (extPortPtr != NULL)
						*extPortPtr = extPortp;
					if (neighborNodePtr != NULL)
						*neighborNodePtr = neighborNodep;
					if (neighborIntPortPtr != NULL)
						*neighborIntPortPtr = neighborPortp;
					if (neighborExtPortPtr != NULL)
						*neighborExtPortPtr = neighborExtPortp;
					IB_EXIT(__func__, VSTATUS_OK);
					return VSTATUS_OK;
				}
			}
		}
	}

	if (nodePtr != NULL)
		*nodePtr = NULL;
	if (intPortPtr != NULL)
		*intPortPtr = NULL;
	if (extPortPtr != NULL)
		*extPortPtr = NULL;
	if (neighborNodePtr != NULL)
		*neighborNodePtr = NULL;
	if (neighborIntPortPtr != NULL)
		*neighborIntPortPtr = NULL;
	if (neighborExtPortPtr != NULL)
		*neighborExtPortPtr = NULL;

	IB_EXIT(__func__, VSTATUS_BAD);
	return VSTATUS_BAD;
}

// -------------------------------------------------------------------------- //

// this just bundles a repetitive CSM formatting block within the
// sm_initialize_port function.  note that unconditionally calling
// smCsmFormatNodeId is a little too expensive given how many times
// sm_initialize_port gets called
#define SM_INIT_PORT_PREP_CSM() \
	if (!csmNodesPrepped) { \
		smCsmFormatNodeId(&localNode, (uint8_t *)sm_nodeDescString(nodep),	\
		portp->index, sm_GetLogPortName(portp), nodep->nodeInfo.NodeGUID); \
		smCsmFormatNodeId(&remoteNode, (uint8_t *)sm_nodeDescString(new_nodep),	\
		new_portp->index, sm_GetLogPortName(new_portp), new_nodep->nodeInfo.NodeGUID); \
		csmNodesPrepped = 1; \
	}

uint8_t *
sm_set_last_hop_path(Node_t * nodep, Port_t * portp, uint8_t * last_hop_path)
{
	if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH && portp->index != 0) {
		/* Get info of ports on the switch, so the DR packet does not have to go out of the
		   switch */
		last_hop_path[0] = 0;
		last_hop_path[1] = 0;
		return NULL;
	} else {
		uint8_t *path;

		path = PathToPort(nodep, portp);

		last_hop_path[0] = 1;
		last_hop_path[1] = path[path[0]];
	}
#if 0
	if (last_hop_path)
		IB_LOG_INFINI_INFO_FMT(__func__,
							   "for port %d" FMT_PN " of node_guid " FMT_U64
							   "is path[0] is %d path[1] is %d\n", portp->index,
							   sm_GetLogPortName(portp), nodep->nodeInfo.NodeGUID, last_hop_path[0], last_hop_path[1]);
	else
		IB_LOG_INFINI_INFO_FMT(__func__,
							   "LR init port for port %d" FMT_PN " of node guid " FMT_U64 "\n",
							   portp->index, sm_GetLogPortName(portp), nodep->nodeInfo.NodeGUID);
#endif
	return last_hop_path;
}

#define ALLOW_SM_TO_OVERRIDE_PORT_DEFINED_FLOW_DISABLE	(1)
#define WORKAROUND_MC_VL_FLOW_CONTROL_DISABLE_ENABLED	(1)

int
anyFlowDisableDifferences(Topology_t * topop, Node_t * nodep, Port_t * portp,
						  uint32 flowControlMask, uint32 * newMask)
{
	int vl;
	int vf;
	int anyChanged = 0;
	VlVfMap_t vlvfmap;
	VirtualFabrics_t *VirtualFabrics = topop->vfs_ptr;

	*newMask = flowControlMask;	// new mask starts by looking like the current mask, gets
								// updated if there are found differences.

	topop->routingModule->funcs.select_vlvf_map(topop, nodep, portp, &vlvfmap);	// select is based
																			// on appropriate
																			// instance of
																			// _select_vlvf_map()

	// On a per-VL basis, the vf's are identified. 
	// If ANY of those VF explicitly disable flow control for that vl, then it is to be
	// disabled for all VF that use that vl via this port.
	for (vl = 0; vl < STL_MAX_VLS; vl++) {
		int disableFlowControlForThisVL = 0;
		uint32 vlMaskBitToChange;
		// VL 15 flow control supersedes any VF-defined value
		// so use the passed-in value for the disable (rather than the VF's)
		if (vl == 15) {
			disableFlowControlForThisVL = (flowControlMask >> 15) & 1;
		}

#ifdef WORKAROUND_MC_VL_FLOW_CONTROL_DISABLE_ENABLED
		// Multicast VLs flow control supersedes any VF-defined value
		// so use the global multicast VL mask for the disable (rather than the
		// VF's)
		if (sm_config.switch_multicast_vl_mask & (1 << vl)) {
			disableFlowControlForThisVL = 1;
		}
#endif /* WORKAROUND_MC_VL_FLOW_CONTROL_DISABLE_ENABLED */

		for (vf = 0; (vf = bitset_find_next_one(&vlvfmap.vf[vl], vf)) != -1; ++vf){
			if (VirtualFabrics->qos_all[VirtualFabrics->v_fabric_all[vf].qos_index].flowControlDisable) {
				disableFlowControlForThisVL = 1;
				break;	// for efficiency, no more have to be checked.
			}
		}

		vlMaskBitToChange = 1 << vl;
		if (disableFlowControlForThisVL) {
			// If not already disabled, disable it in the new mask
			if (!(vlMaskBitToChange & flowControlMask)) {
				*newMask |= vlMaskBitToChange;
				anyChanged = 1;
			}
		} else {
#if ALLOW_SM_TO_OVERRIDE_PORT_DEFINED_FLOW_DISABLE
			// Via conditional compile, 
			// if the FM is allowed to over-ride any port-defined disable, then
			// if flow is disabled for the port when it should not be, re-enable it
			if (vlMaskBitToChange & flowControlMask) {
				*newMask &= ~vlMaskBitToChange;
				anyChanged = 1;
			}
#endif
		}
		bitset_free(&vlvfmap.vf[vl]);
	}

	return anyChanged;
}

Status_t 
sm_verifyPortSpeedAndWidth(Topology_t *topop, Node_t *nodep, Port_t *portp)
{

	Port_t *con_portp;
	uint16_t best_width, best_speed;
	SMLinkPolicyXmlConfig_t  sm_link_policy;
	char buf[80] = {0}, buf2[80] = {0};

	if(!sm_valid_port(portp))
		return(VSTATUS_BAD);
	
	if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH &&
		portp->portData->portInfo.PortNeighborMode.NeighborNodeType == STL_NEIGH_NODE_TYPE_SW)
			sm_link_policy = sm_config.isl_link_policy;
		else
			sm_link_policy = sm_config.hfi_link_policy;



	if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH &&
		portp->portData->portInfo.PortNeighborMode.NeighborNodeType == STL_NEIGH_NODE_TYPE_SW)
			sm_link_policy = sm_config.isl_link_policy;
		else
			sm_link_policy = sm_config.hfi_link_policy;



	/**mark this port as down if speed or width violate policy.**/
	//check if LW.A outside policy 
	if(sm_link_policy.width_policy.enabled) {
		if(sm_link_policy.width_policy.policy &&
			(portp->portData->portInfo.LinkWidth.Active < sm_link_policy.width_policy.policy)) {
			IB_LOG_WARN_FMT(__func__,"node %s "FMT_STL_PORT": Link width (%s) lower than policy spec (%s)",
				sm_nodeDescString(nodep), STL_PORT_PRINTARGS(portp),
				StlLinkWidthToText(portp->portData->portInfo.LinkWidth.Active, buf, sizeof(buf)),
				StlLinkWidthToText(sm_link_policy.width_policy.policy, buf2, sizeof(buf2)));
			if(portp->portData->portInfo.PortStates.s.PortState != IB_PORT_INIT)
				sm_bounce_port(topop, nodep, portp);
			else
				portp->portData->linkPolicyViolation |= LINK_POLICY_VIOLATION_MIN;
			return(VSTATUS_BAD);
		}
	}
	
	//check if LS.A outside policy 
	if(sm_link_policy.speed_policy.enabled) {
		if(sm_link_policy.speed_policy.policy &&
			(portp->portData->portInfo.LinkSpeed.Active < sm_link_policy.speed_policy.policy)) {
			IB_LOG_WARN_FMT(__func__,"node %s "FMT_STL_PORT": Link Speed (%s) lower than policy spec (%s)",
				sm_nodeDescString(nodep), STL_PORT_PRINTARGS(portp),
				StlLinkSpeedToText(portp->portData->portInfo.LinkSpeed.Active, buf, sizeof(buf)),
				StlLinkSpeedToText(sm_link_policy.speed_policy.policy, buf2, sizeof(buf2)));
			if(portp->portData->portInfo.PortStates.s.PortState != IB_PORT_INIT)
				sm_bounce_port(topop, nodep, portp);
			else
				portp->portData->linkPolicyViolation |= LINK_POLICY_VIOLATION_MIN;
			return(VSTATUS_BAD);
		}
	}
	
	// no min policy violation detected, clear any previous flag set
	portp->portData->linkPolicyViolation &= ~LINK_POLICY_VIOLATION_MIN;
	
	/* 
	 *  find the other side of the cable.
	 */
	if (portp->index == 0) {
		con_portp = portp;
	} else {
		con_portp = sm_find_port(topop, portp->nodeno, portp->portno);
	}

	//We may not have discovered connected port yet in which case we can't enforce
	// the "supported" policy, so just return. 
	if(!sm_valid_port(con_portp))
		return(VSTATUS_OK);

	// When the legacy LW policy and/or LS policy are enabled, and the PSD policy is
	// enabled, the relationship between these policies is still under architectural
	// design.  For now, when PSD is enabled, skip check of the LW and LS policies.
	if (!sm_config.port_subdivision_enabled) {
		//check if LW.A is not highest common supported
		best_width = StlBestLinkWidth(portp->portData->portInfo.LinkWidth.Supported &
												con_portp->portData->portInfo.LinkWidth.Supported) ;
		if(portp->portData->portInfo.LinkWidth.Active != best_width) {
			IB_LOG_WARN_FMT(__func__,"node %s nodeGuid "FMT_U64" "FMT_STL_PORT": Link width (%u) not set to highest supported width (%u).",
				sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID, STL_PORT_PRINTARGS(portp),
				StlLinkWidthToInt(portp->portData->portInfo.LinkWidth.Active),
				StlLinkWidthToInt(best_width));
			if(sm_link_policy.width_policy.enabled) {
				if(portp->portData->portInfo.PortStates.s.PortState != IB_PORT_INIT){
					//We will bounce port from the switch side to bring it back to init, 
					// This may cause problems in back to back configurations. Link Policy can be disabled
					// in this case to avoid using this feature.
					sm_bounce_link(topop, nodep, portp);
				}
				else {
					portp->portData->linkPolicyViolation |= LINK_POLICY_VIOLATION_SUP;
					con_portp->portData->linkPolicyViolation |= LINK_POLICY_VIOLATION_SUP;
				}
				return(VSTATUS_BAD);
			}
		}

		//Check if LS.A is not highest common supported
		best_speed = StlBestLinkSpeed(portp->portData->portInfo.LinkSpeed.Supported &
											con_portp->portData->portInfo.LinkSpeed.Supported) ;
		if(portp->portData->portInfo.LinkSpeed.Active != best_speed) {
			char buffer1[16], buffer2[16];
			IB_LOG_WARN_FMT(__func__,"node %s nodeGuid "FMT_U64" "FMT_STL_PORT": Link Speed (%s) not set to highest supported speed (%s)",
				sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID, STL_PORT_PRINTARGS(portp),
				StlLinkSpeedToText(portp->portData->portInfo.LinkSpeed.Active, buffer1, 16),
				StlLinkSpeedToText(best_speed, buffer2, 16));
			if(sm_link_policy.speed_policy.enabled) {
				if(portp->portData->portInfo.PortStates.s.PortState != IB_PORT_INIT) {
					//We will bounce port from the switch side to bring it back to init,
					//This may cause problems in back to back configurations. Link Policy can be disabled
					// in this case to avoid using this feature.
					sm_bounce_link(topop, nodep, portp);
				}
				else {
					portp->portData->linkPolicyViolation |= LINK_POLICY_VIOLATION_SUP;
					con_portp->portData->linkPolicyViolation |= LINK_POLICY_VIOLATION_SUP;
				}
				return(VSTATUS_BAD);
			}
		}
	}

	//link ok, make sure violation cleared on both ports portData so link
	//can reenter fabric if removed

	portp->portData->linkPolicyViolation &= ~LINK_POLICY_VIOLATION_SUP;
	con_portp->portData->linkPolicyViolation &= ~LINK_POLICY_VIOLATION_SUP;

	return(VSTATUS_OK);
}

/**
 * Test if LID is in multicast/collective space.
 * Can also just pass in multicast mask bit count, but matchBits
 * must be <= 20.
 *
 * @param matchBits number of leading 1's that must be in @c lid for @c lid to NOT be considered a unicast LID
 */
static int
is_valid_8B_10B_unicast_lid(STL_LID lid, uint8_t matchBits)
{
	DEBUG_ASSERT(matchBits <= 20);

	if (lid >= 0xFFFFF)
		return 0;

	uint32_t mask = ((1 << matchBits) - 1) << (20 - matchBits);
	if (mask != 0 && (lid & mask) == mask)
		return 0;

	return 1;
}

/**
 * Different from smValidatePortPKey() in that both PKeys must be
 * full PKeys, not at least one PKey must be full.
 */
static int
valid_full_portPKey(uint16_t pkey, uint16_t tblSize, Port_t *p, int is10B)
{
	if (PKEY_TYPE(pkey) != PKEY_TYPE_FULL)
		return 0;

	int i;
	for (i = 0; i < tblSize; ++i) {
		uint16_t k = p->portData->pPKey[i].AsReg16;
		if (PKEY_VALUE(k) == 0)
			continue; // TODO sanity check, 0x8000 should never happen. Can remove?

		if (is10B)
			k &= 0xfff0;

		if (PKEY_TYPE(k) == PKEY_TYPE_FULL &&
			PKEY_VALUE(k) == PKEY_VALUE(pkey))
			return 1;
	}

	return 0;
}

static boolean _vport_compute_lid_check(const PortData_t *pd, uint32_t *valuep,
	uint32_t *maskp);
static boolean _vport_switch_slid_expected(const PortData_t *hfiPd,
	uint32_t *filterp, uint32_t *ignorep);
static uint32_t _switch_slid_readback_lmc(uint32_t ignoreMask);

Status_t
sm_initialize_port(ParallelSweepContext_t *psc, SmMaiHandle_t *fd, Topology_t * topop, Node_t * nodep, Port_t * portp, SmpAddr_t * addr)
{
	Node_t *new_nodep;
	Port_t *new_portp;
	Port_t *mask3Portp;
	Port_t *new_mask3Portp;
	Status_t status = VSTATUS_OK;
	STL_PORT_INFO portInfo;
	STL_PORT_INFO_EXTENSION portInfoExtension;
	uint8_t needSet = 0;
	uint8_t smslChange = 0;
	uint8_t enforcePkey = 0;
	uint16_t highVlLimit = 0;
	SmCsmNodeId_t localNode, remoteNode;
	int csmNodesPrepped = 0;
	uint32_t amod = 0;
	VirtualFabrics_t *VirtualFabrics = topop->vfs_ptr;
	uint8_t maxLinkMTU;
	SMLinkPolicyXmlConfig_t  sm_link_policy;
	uint16_t desiredPortPacketFormats;

	// Setup the port MTU per VL map.
	int vl, vf, mtu;
	VlVfMap_t vlvfmap;

	/* 
	 *  find the other side of the cable.
	 */
	if (portp->index == 0) {
		new_portp = portp;
	} else {
		new_portp = sm_find_port(topop, portp->nodeno, portp->portno);
	}

	/* PR 105589 - SM crash after failing to get portinfo from switch to switch link */
	if (new_portp == NULL || new_portp->state == IB_PORT_DOWN) {
		if (new_portp && nodep->nodeInfo.NodeType == NI_TYPE_SWITCH
			&& (new_nodep = sm_find_port_node(topop, new_portp))) {
			if (new_nodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {

				SM_INIT_PORT_PREP_CSM();
				smCsmLogMessage(CSM_SEV_NOTICE, CSM_COND_FABRIC_INIT_ERROR, &localNode,
								&remoteNode,
								"Failed to init switch-to-switch link which was reported down");

				IB_EXIT(__func__, VSTATUS_INVALID_PORT);
				return (VSTATUS_INVALID_PORT);
			}
		}
		IB_LOG_WARN_FMT(__func__,
						"port on other side of node %s index %d "FMT_STL_PORT" is not active",
						sm_nodeDescString(nodep), nodep->index, STL_PORT_PRINTARGS(portp));
		IB_EXIT(__func__, VSTATUS_BAD);
		return (VSTATUS_BAD);
	}

	new_nodep = sm_find_port_node(topop, new_portp);
	if (new_nodep == NULL) {
		IB_LOG_WARN_FMT(__func__, "Cannot find port-node %s index %d "FMT_STL_PORT,
						sm_nodeDescString(nodep), nodep->index, STL_PORT_PRINTARGS(portp));
		IB_EXIT(__func__, VSTATUS_BAD);
		return (VSTATUS_BAD);
	}

	// Mask3 switch attributes are associated with switch port 0
	mask3Portp = portp;
	new_mask3Portp = new_portp;

	if (new_portp != portp) {
		// check remote node to see if switch,
		// if so, get switch port 0
		if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {
			mask3Portp = sm_get_port(nodep, 0);
		}
		if (new_nodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {
			new_mask3Portp = sm_get_port(new_nodep, 0);
		}
	}

	portInfo = portp->portData->portInfo;
	portInfoExtension = portp->portData->portInfoExtension;

	// don't complain about 1x if the port is only enabled for 1x
	// or its port 0 of a switch
	if (portp->index != 0 && portInfo.LinkWidth.Active & STL_LINK_WIDTH_1X
		&& (portInfo.LinkWidth.Enabled & ~STL_LINK_WIDTH_1X)
		&& (new_portp->portData->portInfo.LinkWidth.Enabled & ~STL_LINK_WIDTH_1X)) {
		SM_INIT_PORT_PREP_CSM();
		smCsmLogMessage(CSM_SEV_NOTICE, CSM_COND_FABRIC_INIT_ERROR, &localNode, &remoteNode,
						"Port is running at 1X width");
	}

	/* 
	 *  set some sane default values.
	 */
	if (sm_config.sriov_enabled) {
		if (!portInfo.CapabilityMask4.s.IsSRIOVEnabled) {
			needSet = 1;
			portInfo.CapabilityMask4.s.IsSRIOVEnabled = 1;
		}
	} else {
		if (portInfo.CapabilityMask4.s.IsSRIOVEnabled) {
			needSet = 1;
			portInfo.CapabilityMask4.s.IsSRIOVEnabled = 0;
		}
	}

	maxLinkMTU = Min(portp->portData->mtuSupported, new_portp->portData->mtuSupported);

	portp->portData->vl1 = Min(portp->portData->vl0, new_portp->portData->vl0);
	if (SM_IS_INVALID_VL_CAP(portp->index, portp->portData->vl1)) {
		// WORKAROUND: Diagnostic enhancements to help debug credit loss issues
		IB_LOG_WARN_FMT(__func__,
			"Invalid minimal VL Cap derived for port[%d"FMT_PN":%s] of node %s, nodeGuid "FMT_U64
			", updating from %d to %d.", portp->index, sm_GetLogPortName(portp), StlPortStateToText(portp->state),
			sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID,
			portp->portData->vl1, sm_config.operationalVLs);

		portp->portData->vl1 = sm_config.operationalVLs;

		IB_LOG_WARN_FMT(__func__,
			"Minimal VL Cap derived from port-vl0 %d, new-port-vl0 %d",
			portp->portData->vl0, new_portp->portData->vl0);
	}

	// If we're configuring a pre-configured fabric and we have SCAE disabled, make sure to disable it on every port
	if (portp->portData->portInfo.PortMode.s.IsActiveOptimizeEnabled && !sm_is_scae_allowed(nodep)) {
		portInfo.PortMode.s.IsActiveOptimizeEnabled = 0;
		needSet = 1;
	}

	/***** not applicable to switch ports ****/
	if (nodep->nodeInfo.NodeType != NI_TYPE_SWITCH) {
		if (portInfo.CapabilityMask3.s.IsAddrRangeConfigSupported) {
			if (portInfo.MultiCollectMask.MulticastMask != sm_config.multicast_mask) {
				portInfo.MultiCollectMask.MulticastMask = sm_config.multicast_mask;
				needSet = 1;
			}
			if (portInfo.MultiCollectMask.CollectiveMask != SM_DEFAULT_COLLECTIVE_MASK) {
				portInfo.MultiCollectMask.CollectiveMask = SM_DEFAULT_COLLECTIVE_MASK;
				needSet = 1;
			}
		}
	}

	// applicable to everyone except switch external ports
	if (nodep->nodeInfo.NodeType != NI_TYPE_SWITCH
		|| (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH && portp->index == 0)) {
		if (portInfo.M_Key != sm_config.mkey
			|| portInfo.M_KeyLeasePeriod != sm_mkey_lease_period
			|| portInfo.s1.M_KeyProtectBits != sm_mkey_protect_level) {
			if (smDebugPerf) {
				IB_LOG_INFINI_INFO_FMT(__func__,
									   "Setting Mkey[" FMT_U64 " was " FMT_U64
									   "], mkeyprotect[%d was %d], mkey lease[%d was %d] for %s ["
									   FMT_U64 "], index[%d], port[%d]"FMT_PN, sm_config.mkey,
									   portInfo.M_Key, sm_mkey_protect_level,
									   portInfo.s1.M_KeyProtectBits, sm_mkey_lease_period,
									   portInfo.M_KeyLeasePeriod, sm_nodeDescString(nodep),
									   nodep->nodeInfo.NodeGUID, nodep->index, portp->index,
									   sm_GetLogPortName(portp));
			}
			portInfo.M_Key = sm_config.mkey;
			if (portInfo.M_Key) {
				portInfo.M_KeyLeasePeriod = sm_mkey_lease_period;
				portInfo.s1.M_KeyProtectBits = sm_mkey_protect_level;
			} else {
				portInfo.M_KeyLeasePeriod = 0;
				portInfo.s1.M_KeyProtectBits = 0;
			}
			needSet = 1;
		}
		if (portInfo.SubnetPrefix != sm_config.subnet_prefix) {
			portInfo.SubnetPrefix = sm_config.subnet_prefix;
			needSet = 1;
		}
		if (portp->portData->dirty.portInfo) {
			needSet = 1;
		}
		if (portInfo.LID != portp->portData->lid) {
			portInfo.LID = portp->portData->lid;
			needSet = 1;
		}
		if (portInfo.MasterSMLID != sm_lid) {
			portInfo.MasterSMLID = sm_lid;
			needSet = 1;
		}
		if (portInfo.CapabilityMask3.s.IsMAXLIDSupported && portInfo.MaxLID != STL_GET_UNICAST_LID_MAX()) {
			// Set to greater of max_supported_lid or UNICAST_LID_MAX so that ports need not be bounced
			// unnecessarily when max_supported_lid is altered.
			if (STL_GET_UNICAST_LID_MAX() > UNICAST_LID_MAX) {
				portInfo.MaxLID = STL_GET_UNICAST_LID_MAX();
				needSet = 1;
			}
			else {
				if (portInfo.MaxLID != UNICAST_LID_MAX) {
					portInfo.MaxLID = UNICAST_LID_MAX;
					needSet = 1;
				}
			}
		}
		if (portInfo.s1.LMC != portp->portData->lmc) {
			/* switch that does not support enhanced switch port zero */
			if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH && portp->index == 0
				&& !nodep->switchInfo.u2.s.EnhancedPort0) {
				portInfo.s1.LMC = 0;
			} else
				portInfo.s1.LMC = portp->portData->lmc;
			needSet = 1;
		}
		if (portInfo.s2.MasterSMSL != sm_masterSmSl) {
			portInfo.s2.MasterSMSL = sm_masterSmSl;
			needSet = 1;
			if ((nodep->index == 0) && (portp->index == sm_config.port)) {
				smslChange = 1;
			}
		}
		portInfo.Violations.M_Key = 0;
		portInfo.Violations.P_Key = 0;
		portInfo.Violations.Q_Key = 0;
		if (portInfo.Subnet.Timeout != 17) {
			portInfo.Subnet.Timeout = 17;	/* JMS-6/16/03; (2^subnetTimeout*4.096msec ~= .5sec 
											   lifetime) also used to determine frequency of
											   traps sent */
			needSet = 1;
		}
	}

	/* set required no ops here for non-enhanced switch port zero switches */
	if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH && portp->index == 0
		&& !nodep->switchInfo.u2.s.EnhancedPort0) {
		portInfo.s1.LMC = 0;
		portInfo.LinkWidth.Enabled = STL_LINK_WIDTH_NOP;
		portInfo.PortStates.s.PortState = IB_PORT_NOP;
		portInfo.PortStates.s.PortPhysicalState = IB_PORT_PHYS_NOP;
		portInfo.LinkSpeed.Enabled = STL_LINK_SPEED_NOP;
		portInfoExtension.PortSubdivision.PortSubdivisionPolicy.Enabled = STL_LINK_WIDTH_NOP;
	}

	if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH &&
		portp->portData->portInfo.PortNeighborMode.NeighborNodeType == STL_NEIGH_NODE_TYPE_SW)
			sm_link_policy = sm_config.isl_link_policy;
		else
			sm_link_policy = sm_config.hfi_link_policy;


	// applicable to everyone except enhanced switch port zero
	if (nodep->nodeInfo.NodeType != NI_TYPE_SWITCH
		|| (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH
			&& (portp->index > 0
				|| (portp->index == 0 && nodep->switchInfo.u2.s.EnhancedPort0)))) {

		//SM does not change LS.E or LW.E
		//Determine LWD.E Setting based on value parsed in xml config and active value
		portInfo.LinkWidth.Enabled = STL_LINK_WIDTH_NOP;
		portInfo.LinkSpeed.Enabled = STL_LINK_SPEED_NOP;
		uint16_t lwde = portp->portData->portInfo.LinkWidth.Active;
		// PSD not applicable to CAs, routers, and enhanced switch port zero.
		if (nodep->nodeInfo.NodeType != NI_TYPE_SWITCH
			|| (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH
				&& (portp->index == 0 && nodep->switchInfo.u2.s.EnhancedPort0)))
			portInfoExtension.PortSubdivision.PortSubdivisionPolicy.Enabled = STL_LINK_WIDTH_NOP;

		if(lwde == STL_LINK_WIDTH_4X){
			if(sm_link_policy.link_max_downgrade >= 3)
				lwde |= STL_LINK_WIDTH_3X | STL_LINK_WIDTH_2X | STL_LINK_WIDTH_1X;
			if(sm_link_policy.link_max_downgrade == 2)
				lwde |= STL_LINK_WIDTH_3X | STL_LINK_WIDTH_2X;
			if(sm_link_policy.link_max_downgrade == 1)
				lwde |= STL_LINK_WIDTH_3X;
		}else if(lwde == STL_LINK_WIDTH_3X){
			if(sm_link_policy.link_max_downgrade >= 2)
				lwde |= STL_LINK_WIDTH_2X | STL_LINK_WIDTH_1X;
			if(sm_link_policy.link_max_downgrade == 1)
				lwde |= STL_LINK_WIDTH_2X;
		}else if(lwde == STL_LINK_WIDTH_2X){
			if(sm_link_policy.link_max_downgrade >= 1)
				lwde |= STL_LINK_WIDTH_1X;
		}
		lwde &= portp->portData->portInfo.LinkWidthDowngrade.Supported;
		if (lwde != portp->portData->portInfo.LinkWidthDowngrade.Enabled) {
			needSet=1;
		}

		portInfo.LinkWidthDowngrade.Enabled = lwde;
		//
		portInfo.PortStates.s.PortState = IB_PORT_NOP;
		portInfo.PortStates.s.PortPhysicalState = IB_PORT_PHYS_NOP;
		if (portInfo.s1.LMC != portp->portData->lmc) {
			portInfo.s1.LMC = portp->portData->lmc;
			needSet = 1;
		}
		// Setup Flit Control & Preemption configuration registers.
		//
		// Gen1 only supports implicit interleave indicated by non-zero Max Nest Level RX Supported.

		// Gen2 only supports explicit interleave indicated by VL Marker support.
		// Gen1 to Gen2, no interleave supported.
		// If a future device supports both, give precedence to explicit.
		//
		int explicitInterleaveEnable = 0;
		if ((nodep->nodeInfo.NodeType != NI_TYPE_SWITCH || portp->index > 0) &&
			sm_valid_port(mask3Portp) && sm_valid_port(new_mask3Portp)) {
			explicitInterleaveEnable = MIN(mask3Portp->portData->portInfo.CapabilityMask3.s.IsVLMarkerSupported,
										new_mask3Portp->portData->portInfo.CapabilityMask3.s.IsVLMarkerSupported);

		}

		portInfo.PortMode.s.IsVLMarkerEnabled = explicitInterleaveEnable;

		if (portInfo.PortMode.s.IsVLMarkerEnabled) {
			// set implicit interleave to disabled
			portInfo.FlitControl.Interleave.s.MaxNestLevelTxEnabled = 0;

		} else {
			// set implicit interleave to enabled if both sides support it
			portInfo.FlitControl.Interleave.s.MaxNestLevelTxEnabled =
				MIN(portp->portData->portInfo.FlitControl.Interleave.s.MaxNestLevelRxSupported,
					new_portp->portData->portInfo.FlitControl.Interleave.s.MaxNestLevelRxSupported);
		}


		if (sm_IsInterleaveEnabled(&portInfo)) {
			// set distance mode
			portInfo.FlitControl.Interleave.s.DistanceEnabled =
				portp->portData->portInfo.FlitControl.Interleave.s.DistanceSupported &
				new_portp->portData->portInfo.FlitControl.Interleave.s.DistanceSupported;
			if (portInfo.FlitControl.Interleave.s.DistanceEnabled ==
				(STL_PORT_FLIT_DISTANCE_MODE_1 | STL_PORT_FLIT_DISTANCE_MODE_2)) {
				// Use mode2 if both mode1 and mode2 are supported.
				portInfo.FlitControl.Interleave.s.DistanceEnabled = STL_PORT_FLIT_DISTANCE_MODE_2;
			}

			// Set preemption data
			// The hardware is allowed to return different values than we set for
			// MinInitial and MinTail.
			// We don't want to get stuck every sweep trying to set a value the
			// hardware will never allow.
			// Only set if configured preemption values have changed.
			portInfo.FlitControl.Preemption.MinInitial = SM_PREEMPT_HEAD_DEF / SM_PREEMPT_HEAD_INC;
			portInfo.FlitControl.Preemption.MinTail = SM_PREEMPT_TAIL_DEF / SM_PREEMPT_TAIL_INC;

			portInfo.FlitControl.Preemption.LargePktLimit =
			    	sm_evalPreemptLargePkt(sm_config.preemption.large_packet, nodep);

			if (portp->portData->portInfo.FlitControl.Preemption.LargePktLimit !=
				portInfo.FlitControl.Preemption.LargePktLimit) {
				needSet = 1;
			}

			portInfo.FlitControl.Preemption.SmallPktLimit =
				MIN(sm_evalPreemptSmallPkt(sm_config.preemption.small_packet, nodep),
					portInfo.FlitControl.Preemption.MaxSmallPktLimit);

			if (portp->portData->portInfo.FlitControl.Preemption.SmallPktLimit !=
				portInfo.FlitControl.Preemption.SmallPktLimit) {
				needSet = 1;
			}

			portInfo.FlitControl.Preemption.PreemptionLimit =
				sm_evalPreemptLimit(sm_config.preemption.preempt_limit, nodep);

			if (portp->portData->portInfo.FlitControl.Preemption.PreemptionLimit !=
				portInfo.FlitControl.Preemption.PreemptionLimit) {
				needSet = 1;
			}

		}

		if (portp->portData->portInfo.PortMode.s.IsVLMarkerEnabled !=
			portInfo.PortMode.s.IsVLMarkerEnabled) {
			needSet = 1;
		}
		if (portp->portData->portInfo.FlitControl.Interleave.s.MaxNestLevelTxEnabled !=
			portInfo.FlitControl.Interleave.s.MaxNestLevelTxEnabled) {
			needSet = 1;
		}
		if (portp->portData->portInfo.FlitControl.Interleave.s.DistanceEnabled !=
			portInfo.FlitControl.Interleave.s.DistanceEnabled) {
			needSet = 1;
		}

		// Setup the port MTU per VL map.
		topop->routingModule->funcs.select_vlvf_map(topop, nodep, portp, &vlvfmap);

		// No need to filter by VF membership, as neighbor Mtu does not consume 
		// any resources for unused VLs. Simplifies code.
		// At least 1 VL will belong to the default VF. 
		// This assures that maxVlMtu will be overwritten from default value.
		portp->portData->maxVlMtu = 0;
		for (vl = 0; vl < STL_MAX_VLS; vl++) {
			mtu = 0;
			// VL 15 is mgmt port and should not be assigned to a VF.
			if (vl == 15) {
				bitset_free(&vlvfmap.vf[vl]);
				continue;
			}
			for (vf = 0; (vf = bitset_find_next_one(&vlvfmap.vf[vl], vf)) != -1 ; ++vf){
				mtu = MAX(mtu, VirtualFabrics->v_fabric_all[vf].max_mtu_int);
			}
			// Do not need to change unless part of a VF.
			if (mtu != 0) {
				mtu = MIN(mtu, maxLinkMTU);
				portp->portData->maxVlMtu = MAX(mtu, portp->portData->maxVlMtu);
			}
			if (vl != 15 && mtu != GET_STL_PORT_INFO_NeighborMTU(&portInfo, vl)) {
				PUT_STL_PORT_INFO_NeighborMTU(&portInfo, vl, mtu);
				needSet = 1;
			}
			bitset_free(&vlvfmap.vf[vl]);
		}

		if (portp->portData->maxVlMtu == 0)
			portp->portData->maxVlMtu = maxLinkMTU;

		// Verify VL 15 (Mgmt Port) is at 2k
		mtu = MIN(IB_MTU_2048, portp->portData->maxVlMtu);
		if (mtu != GET_STL_PORT_INFO_NeighborMTU(&portInfo, 15)) {
			PUT_STL_PORT_INFO_NeighborMTU(&portInfo, 15, mtu);
			needSet = 1;
		}
		// PR123793: Check these even if needSet is clear ---
		// B/C the SM could have restarted and the port is already setup correctly,
		// but these multicast parameters are still defaulted.
		if ((portp->index != 0) && (nodep != new_nodep) &&
			(nodep->nodeInfo.NodeType == NI_TYPE_SWITCH) &&
			(new_nodep->nodeInfo.NodeType == NI_TYPE_SWITCH)) {
			uint32_t rate = linkWidthToRate(portp->portData);
			if (rate<IB_STATIC_RATE_2_5G) {
				rate = IB_STATIC_RATE_2_5G;
				if (portp->state <= IB_PORT_INIT) {
					IB_LOG_ERROR_FMT(__func__,
						"Port %d"FMT_PN" of NodeGuid "FMT_U64" [%s] has an invalid "
						"link width or speed. Setting max multicast data rate "
						"to SDR.", portp->index, sm_GetLogPortName(portp),
						nodep->nodeInfo.NodeGUID, sm_nodeDescString(nodep));
				}
			}


			if ((sm_mc_config.disable_mcast_check == McGroupBehaviorStrict)) {
				// update fabric MTU for use in multicast group creation/join requests...
				// we only care about ISL's so that's all we're checking
				if (portp->portData->maxVlMtu < sm_topop->maxMcastMtu) {
					sm_topop->maxMcastMtu = portp->portData->maxVlMtu;
				}

				if (linkrate_lt(rate, sm_topop->maxMcastRate)) {
					sm_topop->maxMcastRate = rate;
				}
			}

			if (portp->portData->maxVlMtu > sm_topop->maxISLMtu) {
				sm_topop->maxISLMtu = portp->portData->maxVlMtu;
			}

			if (linkrate_gt(rate, sm_topop->maxISLRate)) {
				sm_topop->maxISLRate = rate;
			}
		}

		// Error Action is not applicable to Port 0, even if Enhanced
		if ( (nodep->nodeInfo.NodeType != NI_TYPE_SWITCH)
			|| (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH && portp->index > 0) ) {
			if (portInfo.PortErrorAction.AsReg32 != sm_config.defaultPortErrorAction) {
				portInfo.PortErrorAction.AsReg32 = sm_config.defaultPortErrorAction;
				needSet = 1;
			}
		}

		if (portInfo.s4.OperationalVL != portp->portData->vl1) {
			portInfo.s4.OperationalVL = portp->portData->vl1;	/* JSY - interop fix */
			// Workaround for WFR Driver Bug:
			// Driver does not retain the OperationalVL field value configured by the SM.  This causes
			// the SM to issue a Set PortInfo on every sweep.
			// The workaround is to set the OperationalVL field at least once, and ignore all other
			// discrepancies between the OperationalVL and vl1 fields. 
			if (nodep->nodeInfo.NodeType != NI_TYPE_CA || portp->state == IB_PORT_INIT) {
				needSet = 1;
			}
		} else {
			portInfo.s4.OperationalVL = 0;
		}

		// FlowControlMask only applicable to switch external ports
		if ((nodep->nodeInfo.NodeType == NI_TYPE_SWITCH) && (portp->index > 0))   {
			// Update to reliable transport flow control enable/disable for VL15 here
			// The enable/disable for other VL can be configured at the port - keep that config
			// unchanged
			uint32 vl15Disabled = (portInfo.FlowControlMask >> 15) & 1;
			if (vl15Disabled != (sm_config.vl15FlowControlDisable & 1)) {
				portInfo.FlowControlMask = (portInfo.FlowControlMask & 0xffff7fff) |
					((sm_config.vl15FlowControlDisable & 1) << 15);
				needSet = 1;
			}
			// Update any other reliable transport enable/disables for VL that mapped into virtual
			// fabrics keeping the port-defined value unless there is an explicit over-ride based 
			// on the FM configuration
			uint32 newMask;
			if (anyFlowDisableDifferences(topop, nodep, portp, portInfo.FlowControlMask, &newMask)) {
				portInfo.FlowControlMask = newMask;
				needSet = 1;
			}
		}

		if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {
			// Only modify switch external ports (not port 0)
			if (portp->index > 0) {
				// If the neighbor is an HFI and their VL15Credit rate is not the same as the
				// config file, update it
				if (portInfo.PortNeighborMode.NeighborNodeType == STL_NEIGH_NODE_TYPE_HFI) {
					if (portInfo.PortNeighborMode.MgmtAllowed || sm_stl_appliance(portInfo.NeighborNodeGUID)) {
						if (portInfo.BufferUnits.s.VL15CreditRate != 0) {
							portInfo.BufferUnits.s.VL15CreditRate = 0; 
							needSet = 1;
						}
					}  else {
						if (portInfo.BufferUnits.s.VL15CreditRate != sm_config.vl15_credit_rate) {
							portInfo.BufferUnits.s.VL15CreditRate = sm_config.vl15_credit_rate;
							needSet = 1;
						}
					}
				}

				uint8 numVls = (portp->portData->vl1 <= 15 ? portp->portData->vl1 : portp->portData->vl1+1);
				for (vl = 0; vl < MAX(numVls, 16); vl++) {
					if (numVls < 16 && vl==numVls)  // skip to VL15
						vl = 15;

					/*
					 * WORKAROUND: IPoIB ping failing between many nodes on benchmarking cluster
					 *
					 * Modifications to the MYR switch firmware to workaround this issue, causes the firmware
					 * to ignore data in the PortInfo.XmitQ fields in a Set PortInfo request.  Because the
					 * firmware does not retrain the data, this causes the FM to send a Set PortInfo request
					 * with every sweep.  Until a permanent solution has been implemented, the FM will ignore
					 * the data in the PortInfo.XmitQ fields from a Get PortInfo response.
					 */
					if (portInfo.XmitQ[vl].VLStallCount !=
						portp->portData->portInfo.XmitQ[vl].VLStallCount) {
						portInfo.XmitQ[vl].VLStallCount =
							portp->portData->portInfo.XmitQ[vl].VLStallCount;
#ifdef STL_VERIFY_PORTINFO_XMITQ_ENABLE						
						needSet = 1;
#endif /* STL_VERIFY_PORTINFO_XMITQ_ENABLE */						
					}
					if (portInfo.XmitQ[vl].HOQLife != sm_config.hoqlife_vl_n2[vl]) {
						portInfo.XmitQ[vl].HOQLife = sm_config.hoqlife_vl_n2[vl];
#if defined(STL_VERIFY_PORTINFO_XMITQ_ENABLE) || defined(STL_SET_HOQLIFE_PER_VL_ENABLE)
						// WORKAROUND: IPoIB ping failing between many nodes on benchmarking cluster
						//
						// For details on this workaround, reference above comment.  For now as a temporary
						// workaround, only update the port HOQLife during the first sweep, or when
						// the port was bounced.
						if ((topology_passcount == 0) || (portp->state == IB_PORT_INIT)) {
							needSet = 1;
						}
#endif /* STL_VERIFY_PORTINFO_XMITQ_ENABLE || STL_SET_HOQLIFE_PER_VL_ENABLE */						
					}
				}
			}
		} else {
			// Set to 0 for non-switch nodes
			for (vl = 0; vl < STL_MAX_VLS; vl++) {
				portInfo.XmitQ[vl].VLStallCount = 0x0;
				portInfo.XmitQ[vl].HOQLife = 0x0;
			}
		}
	} // end everyone except switch port zero

	if (portp->state != IB_PORT_DOWN) {

		if ((status = sm_set_portPkey(psc, fd, topop, nodep, portp, new_nodep, new_portp, addr, &enforcePkey, &highVlLimit)) != VSTATUS_OK) {
			IB_EXIT(__func__, status);
			return (status);
		}
	}

	if (((portp->index == 0) && !nodep->switchInfo.u2.s.EnhancedPort0) || (portp->portData->vl0 == 1)) {	// Only 1 VL supported
		highVlLimit = 0;
	}

	if (portInfo.VL.HighLimit != highVlLimit) {
		portInfo.VL.HighLimit = highVlLimit;
		needSet = 1;
	}

	if (portInfo.s3.LinkInitReason != STL_LINKINIT_REASON_LINKUP) {
		portInfo.s3.LinkInitReason  = STL_LINKINIT_REASON_LINKUP;
		needSet = 1;
	}

	/* check pkey enforcement on switch external ports, N/A for HFIs and switch port 0 */
	if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH && portp->index > 0) {
		if (enforcePkey) {
			if (!portInfo.s3.PartitionEnforcementInbound) {
				portInfo.s3.PartitionEnforcementInbound = 1;
				needSet = 1;
			}
			if (!portInfo.s3.PartitionEnforcementOutbound) {
				portInfo.s3.PartitionEnforcementOutbound = 1;
				needSet = 1;
			}
		} else {
			if (portInfo.s3.PartitionEnforcementInbound) {
				portInfo.s3.PartitionEnforcementInbound = 0;
				needSet = 1;
			}
			if (portInfo.s3.PartitionEnforcementOutbound) {
				portInfo.s3.PartitionEnforcementOutbound = 0;
				needSet = 1;
			}
		}
	}

	/* configure SLID security for ingress switch port */
	if (sm_stl_port(portp)) {
		if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH && portp->index > 0
			&& new_nodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {
			// switch to switch links trusted, reset ingress switch port fields
			if (portInfo.LID || portInfo.s1.LMC) {
				portInfo.LID = 0;
				portInfo.s1.LMC = 0;
				needSet = 1;
			}
		} else if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH
				   && new_nodep->nodeInfo.NodeType == NI_TYPE_CA) {
			// switch to HFI links not trusted
			if (!sm_config.sma_spoofing_check) {
				// debug mode: instruct SMA to disable SLID security checking 
				if (portInfo.LID != STL_LID_PERMISSIVE) {
					portInfo.LID = STL_LID_PERMISSIVE;
					portInfo.s1.LMC = 0;
					needSet = 1;
				}
			} else {
				// production mode: initialize ingress switch port fields with
				// neighbor FI fields
				if (portInfo.LID != new_portp->portData->lid) {
					portInfo.LID = new_portp->portData->lid;
					needSet = 1;
				}
				if (portInfo.s1.LMC != new_portp->portData->lmc) {
					/*
					 * When sm_set_switch_vport_slid_check() has widened this
					 * port's SLID check for the neighbor HFI's VPort LIDs, the
					 * switch reports an LMC derived from the low bits of the
					 * widened mask.  That is not a LID/LMC change; Setting the
					 * physical LMC here would make the switch reset the check
					 * every sweep.
					 */
					uint32_t vFilter, vIgnore;
					boolean slidWidened =
						new_portp->portData->virtualizationEnabled &&
						new_portp->portData->vports &&
						_vport_switch_slid_expected(new_portp->portData, &vFilter, &vIgnore) &&
						vIgnore != (uint32_t)((1U << new_portp->portData->lmc) - 1) &&
						portInfo.s1.LMC == _switch_slid_readback_lmc(vIgnore);
					if (!slidWidened)
					{
						portInfo.s1.LMC = new_portp->portData->lmc;
						needSet = 1;
					}
				}
			}
		}

		// If the neighbor of this switch port is an appliance, give this port the permissive lid
		// This may also be done during SP0 initialization (see sm_initialize_switch_LR_DR())
		if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH && portp->index > 0 &&
			sm_stl_appliance(portp->portData->portInfo.NeighborNodeGUID)) {
			portInfo.LID = STL_LID_PERMISSIVE;
			portInfo.s1.LMC = 0;
			needSet = 1;
		}
	}

	if ((nodep->nodeInfo.NodeType == NI_TYPE_SWITCH) && (portp->index == 0)) {
		/* Switch port zero */
		desiredPortPacketFormats = portInfo.PortPacketFormats.Supported;
	} else {
		desiredPortPacketFormats = portInfo.PortPacketFormats.Supported & new_portp->portData->portInfo.PortPacketFormats.Supported;
		if ((nodep->nodeInfo.NodeType == NI_TYPE_SWITCH)
		&& (new_nodep->nodeInfo.NodeType == NI_TYPE_SWITCH)) {
			/* Interswitch link */
			// 8B and 10B are deprecated in CN5000
			uint16 packetFormatsCheck = STL_PORT_PACKET_FORMAT_9B|STL_PORT_PACKET_FORMAT_16B;
			if ((portInfo.PortPacketFormats.Supported & packetFormatsCheck) != packetFormatsCheck) {
				/* Interswitch links should always support all formats */
				IB_LOG_WARN_FMT(__func__,
					"Switch Port %d"FMT_PN" of NodeGuid "FMT_U64" [%s] does not support all expected port packet formats (%x). "
					"Some paths may not work.", portp->index, sm_GetLogPortName(portp),
					nodep->nodeInfo.NodeGUID, sm_nodeDescString(nodep),portInfo.PortPacketFormats.Supported);
			}
		}
	}

        /* Deprecate support for 8B and 10B packet formats */
        if (desiredPortPacketFormats & (STL_PORT_PACKET_FORMAT_8B | STL_PORT_PACKET_FORMAT_10B)) {
                desiredPortPacketFormats &= ~(STL_PORT_PACKET_FORMAT_8B | STL_PORT_PACKET_FORMAT_10B);
                IB_LOG_DEBUG1_FMT(__func__,
                        "Port %d"FMT_PN" of NodeGuid "FMT_U64" [%s] will not support deprecated 8B and 10B packet formats (%x:%x). "
                        "Some paths may not work.", portp->index, sm_GetLogPortName(portp),
                        nodep->nodeInfo.NodeGUID, sm_nodeDescString(nodep),portInfo.PortPacketFormats.Supported, desiredPortPacketFormats);
        }

	// 8B|10B eligibility check is skipped for ISLs
	if (!portp->portData->isIsl) {
		// Disable 8B or 10B packet formats on ports if port a) does not have a
		// matching PKey in its PKey table or b) LID exceeds the 8B/10B space.
		//
		// Note that these checks may not disable 8B/10B on switch port peers of an HFI
		// if that switch port:
		// 	a) does not have the same LID as its HFI peer (switch port LID = permissive
		// 	LID; LID security not in effect)
		// or
		// 	b) PKey enforcement is disabled on that switch port because the HFI peer is
		// 	not a member of at least one security-enabled VF
		// But checks will still work accurately on the HFI side
		int validUnicastLid = 0;
		if (nodep->nodeInfo.NodeType == NI_TYPE_CA) {
			validUnicastLid = is_valid_8B_10B_unicast_lid(portInfo.LID,
				portInfo.MultiCollectMask.MulticastMask);
		} else if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {
			validUnicastLid = (portInfo.LID == STL_LID_PERMISSIVE ||
				is_valid_8B_10B_unicast_lid(portInfo.LID,
				nodep->switchInfo.MultiCollectMask.MulticastMask));
		}

		int skipPkey = (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH &&
			portp->index > 0 && !enforcePkey);
		if ((desiredPortPacketFormats & STL_PORT_PACKET_FORMAT_8B) &&
			(!sm_config.P_Key_8B || !validUnicastLid ||
			 (!skipPkey && !valid_full_portPKey(sm_config.P_Key_8B,
				nodep->nodeInfo.PartitionCap, portp, 0)))) {
			desiredPortPacketFormats &= ~STL_PORT_PACKET_FORMAT_8B;
		}

		if ((desiredPortPacketFormats & STL_PORT_PACKET_FORMAT_10B) &&
			(!sm_config.P_Key_10B || !validUnicastLid ||
			 (!skipPkey && !valid_full_portPKey(sm_config.P_Key_10B,
				nodep->nodeInfo.PartitionCap, portp, 1)))) {
			desiredPortPacketFormats &= ~STL_PORT_PACKET_FORMAT_10B;
		}
	}

	if (portInfo.PortPacketFormats.Enabled != desiredPortPacketFormats) {
		portInfo.PortPacketFormats.Enabled = desiredPortPacketFormats;
		needSet = 1;
	}

	// Set the fabric wide P_Key_8B value for all ports
	if (portInfo.P_Keys.P_Key_8B != sm_config.P_Key_8B) {
		if ((!sm_config.P_Key_8B) || (portInfo.PortPacketFormats.Enabled & STL_PORT_PACKET_FORMAT_8B)) {
			portInfo.P_Keys.P_Key_8B = sm_config.P_Key_8B;
			needSet = 1;
		}
	}

	// Set the fabric wide P_Key_10B value for all ports
	if (portInfo.P_Keys.P_Key_10B != sm_config.P_Key_10B) {
		if ((!sm_config.P_Key_10B) || (portInfo.PortPacketFormats.Enabled & STL_PORT_PACKET_FORMAT_10B)) {
			portInfo.P_Keys.P_Key_10B = sm_config.P_Key_10B;
			needSet = 1;
		}
	}

	// New for CN5K switches, only makes sense to enable if IsFineGrainedSupported is also enabled
	// OPA100 HW will not utilize this and should not determine if a port info needs set on OPA100
	// On OPA100, the IsFineGrainedSupported bit should always be 0
	if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH && 
		nodep->switchInfo.CapabilityMask.s.IsFineGrainedSupported == 1 && portInfo.Rc29bControl.s.Rc29bEnable != 1) {
		// May be a future need for a routing hook to set these values based on routing algorithm
		// For now, just enable with default values
		portInfo.Rc29bControl.s.Rc29bEnable = 1;
		portInfo.Rc29bControl.s.Rc109bRc21 = 0;
		portInfo.Rc29bControl.s.Rc109bRc20 = 0;
		needSet = 1;
	}

	if (strlen((char *)portInfo.PortName.NameString) == 0) {
		// The PortName field is a new field introduced in CN5K.  To avoid unnecessary
		// requests to set this field for opa100 devices, this field will be treated
		// as an optional field.  The setting of this field will be handled when other
		// mandatory PortInfo fields are set.
		snprintf((char *)portInfo.PortName.NameString, sizeof(portInfo.PortName.NameString), FMT_DEF_PN, portp->index);
	}

	if (sm_is_portinfoext_needed(portp->index, &portp->portData->portInfo, &nodep->switchInfo, SM_PIE_CHECK_PSD)) {
		/* Set Port Virtual LID Subfields related fields. */
		if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {
			if (portInfoExtension.VirtualLIDSubfields.DLIDTop.s.DLID != nodep->switchInfo.LinearFDBTop) {
				if (sm_config.sm_debug_routing)
					IB_LOG_WARN_FMT(__func__,
						"Switch Port %d"FMT_PN" of NodeGuid "FMT_U64" [%s] DLID Top (%d) not initialized correctly. "
						"Setting to switch LinearFDBTop (%d).", portp->index, sm_GetLogPortName(portp),
						nodep->nodeInfo.NodeGUID, sm_nodeDescString(nodep), portInfoExtension.VirtualLIDSubfields.DLIDTop.s.DLID,
						nodep->switchInfo.LinearFDBTop);
				needSet = 1;
				portInfoExtension.VirtualLIDSubfields.DLIDTop.s.DLID = nodep->switchInfo.LinearFDBTop;
			}
		}

	}

	if (needSet == 1 || sm_config.forceAttributeRewrite) {
		amod = portp->index;

		psc_unlock(psc);
		status = SM_Set_PortInfo(fd ? fd : fd_topology, (1 << 24) | amod, addr, &portInfo,
			(portp->portData->portInfo.M_Key == 0) ? sm_config.mkey : portp->portData->portInfo.M_Key, NULL);
		psc_lock(psc);

		if (status != VSTATUS_OK) {
			SM_INIT_PORT_PREP_CSM();
			smCsmLogMessage(CSM_SEV_NOTICE, CSM_COND_FABRIC_INIT_ERROR, &localNode, &remoteNode,
							"Failed to set portinfo for node");
			status = sm_popo_port_error(&sm_popo, topop, portp, status);
			IB_EXIT(__func__, status);
			return (status);
		}

		if (sm_is_portinfoext_needed(portp->index, &portp->portData->portInfo, &nodep->switchInfo, SM_PIE_CHECK_PSD)) {
			psc_unlock(psc);
			status = SM_Set_PortInfoExtension(fd ? fd : fd_topology, (1 << 24) | amod, addr, &portInfoExtension,
				(portp->portData->portInfo.M_Key == 0) ? sm_config.mkey : portp->portData->portInfo.M_Key, NULL);
			psc_lock(psc);
			if (status != VSTATUS_OK) {
				SM_INIT_PORT_PREP_CSM();
				smCsmLogMessage(CSM_SEV_NOTICE, CSM_COND_FABRIC_INIT_ERROR, &localNode, &remoteNode,
								"Failed to set portinfoextension for node");
				status = sm_popo_port_error(&sm_popo, topop, portp, status);
				IB_EXIT(__func__, status);
				return (status);
			}
		}

		portp->portData->dirty.portInfo=0;

		if (strlen((char *)portInfo.PortName.NameString) == 0) {
			snprintf((char *)portInfo.PortName.NameString, sizeof(portInfo.PortName.NameString), FMT_DEF_PN, portp->index);
			if (sm_config.debug) {
				IB_LOG_WARN_FMT(__func__, "PortName %s of Port %d"FMT_PN" on %s not set in response packet",
								portInfo.PortName.NameString, portp->index, sm_GetLogPortName(portp), sm_nodeDescString(nodep));
			}
		}

		/* Don't check preempt values, hardware can round off. */

		/* 
		 *  update the STL_PORT_INFO for SA queries. Set returns back actual settings (Get)
		 */
		portp->portData->portInfo = portInfo;
		portp->portData->portInfoExtension = portInfoExtension;
		sm_popo_update_port_state(&sm_popo, portp, &portp->portData->portInfo.PortStates);
		if (sm_config.mkey && sm_config.mkey != portInfo.M_Key) {
			SM_INIT_PORT_PREP_CSM();
			smCsmLogMessage(CSM_SEV_NOTICE, CSM_COND_FABRIC_INIT_ERROR, &localNode, &remoteNode,
							"Node returned MKEY of [" FMT_U64 "] when MKEY of [" FMT_U64
							"] was requested", portInfo.M_Key, sm_config.mkey);
		}
#if defined(IB_STACK_OPENIB)
		if (smslChange) {
			IB_LOG_INFINI_INFO0("smsl refresh");
			status = ib_refresh_devport();
			if (status != VSTATUS_OK) {
				IB_LOG_ERRORRC("cannot refresh smsl rc:", status);
			}
		}
#endif
	}


	if (portp->state == IB_PORT_DOWN) {
		IB_EXIT(__func__, VSTATUS_OK);
		return (VSTATUS_OK);
	}

	IB_EXIT(__func__, status);
	return (status);
}

uint8_t
is_switch_on_list(SwitchList_t * swlist_head, Node_t * switchp)
{
	SwitchList_t *sw;
	for_switch_list_switches(swlist_head, sw) {
		if (sw->switchp == switchp)
			return 1;
	}

	return 0;
}

/* Returns list of switches connected to the node, whose initDone flag is not set*/
Status_t
sm_get_uninit_connected_switch_list(Topology_t * topop, Node_t * nodep,
									SwitchList_t ** swlist_head)
{
	SwitchList_t *peer_sw, *prev_sw;
	Node_t *neighborNodep;
	Port_t *portp;

	*swlist_head = NULL;
	prev_sw = NULL;

	for_all_ports(nodep, portp) {
		if (!sm_valid_port(portp) || portp->state <= IB_PORT_DOWN)
			continue;
		if (portp->index == 0) {
			continue;
		} else {
			neighborNodep = sm_find_node(topop, portp->nodeno);
			if (!neighborNodep)
				continue;
			if (neighborNodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {
				if (neighborNodep->initDone)
					continue;
				if (is_switch_on_list(*swlist_head, neighborNodep))	/* we've already added the
																	   switch to the list */
					continue;
				peer_sw = (SwitchList_t *) malloc(sizeof(SwitchList_t));
				if (peer_sw == NULL) {
					IB_LOG_ERROR0("can't malloc node !");
					return VSTATUS_NOMEM;
				}
				if (*swlist_head == NULL)
					*swlist_head = peer_sw;

				peer_sw->switchp = neighborNodep;
				peer_sw->parent_portno = portp->index;
				peer_sw->next = NULL;
				if (prev_sw)
					prev_sw->next = peer_sw;
				prev_sw = peer_sw;
			}
		}
	}

	return VSTATUS_OK;
}

void
sm_delete_switch_list(SwitchList_t * sw)
{
	SwitchList_t *tmp;

	while (sw) {
		tmp = sw;
		sw = sw->next;
		free(tmp);
	}

}

Status_t
sm_prep_switch_layer_LR_DR(Topology_t * topop, Node_t * nodep, SwitchList_t * swlist_head,
						   int rebalance)
{
	Port_t *swportp,*temportp;
	Status_t status = VSTATUS_OK;
	int routing_needed = 0;
	SwitchList_t *sw;
	int retry_count;

	if (sm_config.sm_debug_routing && topology_passcount)
		IB_LOG_INFINI_INFO_FMT(__func__, "Prep switch %s: "FMT_U64,
								sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID);

	swportp = sm_get_port(nodep, 0);

	if (!sm_valid_port(swportp)) {
		IB_LOG_WARN_FMT(__func__, "Failed to get Port 0 of Switch %s " FMT_U64,
			sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID);
		return VSTATUS_BAD;
	}
	if (swportp->state == IB_PORT_DOWN) {
		IB_LOG_WARN_FMT(__func__, "DOWN state for Port 0 of Switch %s " FMT_U64,
			sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID);
		return VSTATUS_BAD;
	}

	for_switch_list_switches(swlist_head, sw) {
		temportp = sm_get_port(sw->switchp, 0);
		if (!sm_valid_port(temportp) || temportp->state == IB_PORT_DOWN) {
			IB_LOG_WARN_FMT(__func__, "DOWN state for Port 0 of Switch %s " FMT_U64,
				sm_nodeDescString(sw->switchp), sw->switchp->nodeInfo.NodeGUID);
			return VSTATUS_BAD;
		}
		if ((!bitset_test(&old_switchesInUse, sw->switchp->swIdx) || rebalance) ||
			(sw->switchp->old &&
			 (sw->switchp->initPorts.nset_m ||
			  !bitset_equal(&sw->switchp->activePorts, &sw->switchp->old->activePorts)) &&
			 topop->routingModule->funcs.handle_fabric_change(topop, sw->switchp->old, sw->switchp))) {
			// New switch or rebalance or redundant ISL which may be used for switch traffic lost.
			if (sm_config.sm_debug_routing && topology_passcount)
				IB_LOG_INFINI_INFO_FMT(__func__, "Routing needed for switch %s: "FMT_U64,
					sm_nodeDescString(sw->switchp), sw->switchp->nodeInfo.NodeGUID);

			routing_needed = 1;
		} else {
			routing_needed = 0;
		}

		// IB_LOG_INFINI_INFO_FMT(__func__, "switch "FMT_U64,
		// sw->switchp->nodeInfo.NodeGUID);
		retry_count = 0;
		do {
			if (!nodep->noLRDRSupport && (retry_count < (SmaEnableLRDR_MAX_RETRIES - 1))) {
				if (retry_count > 0) {
					IB_LOG_INFINI_INFO_FMT(__func__,
										   "Retrying %s programming/initialization for the switch %s "
										   FMT_U64 " with mixed LR-DR SMPs",
										   sm_fwd_table_type_str(topop),
										   sm_nodeDescString(sw->switchp), 
										   sw->switchp->nodeInfo.NodeGUID);
				}
				status =
					sm_initialize_switch_LR_DR(sm_topop, sw->switchp, swportp,
											   sw->parent_portno, routing_needed);
			} else {
				if (retry_count > 0){
					/* Last attempt, fall back to using pure DR */
					IB_LOG_INFINI_INFO_FMT(__func__,
										   "%s programming/initialization for the switch %s "
										   FMT_U64 " failed with mix LR-DR SMPs,"
										   "retrying with pure DR SMPs",
										   sm_fwd_table_type_str(topop),
										   sm_nodeDescString(sw->switchp),
										   sw->switchp->nodeInfo.NodeGUID);
				}
				status =
					sm_initialize_switch_LR_DR(sm_topop, sw->switchp, NULL, sw->parent_portno,
											   routing_needed);
				if (status == VSTATUS_OK && !nodep->noLRDRSupport) {
					/* Succeeded with pure DR SMPs */
					nodep->noLRDRSupport = 1;	// mark the parent switch as not supporting LR
												// DR
					IB_LOG_INFINI_INFO_FMT(__func__,
										   "switch %s " FMT_U64
										   " does not support initializing switches connected to it with mixed LR-DR SMPs ",
										   sm_nodeDescString(nodep),
										   nodep->nodeInfo.NodeGUID);
					IB_LOG_INFINI_INFO_FMT(__func__,
										   "All nodes connected to switch %s " FMT_U64
										   " will be initialized with pure DR SMPs",
										   sm_nodeDescString(nodep),
										   nodep->nodeInfo.NodeGUID);
				}
			}
			retry_count++;
		} while (status != VSTATUS_OK && retry_count < SmaEnableLRDR_MAX_RETRIES);

		if (status != VSTATUS_OK ) {
					IB_LOG_INFINI_INFO_FMT(__func__,
								   "Basic initialization failed for switch %s " FMT_U64,
								   sm_nodeDescString(sw->switchp),
								   sw->switchp->nodeInfo.NodeGUID);
			break;
		}
	}

	return status;
}

/* Programs switches in LR-DR wave by traversing the switches starting at
 * the head switch (switch next to SM) and going through the connected switches
 * in the order they were discovered.
 * Head switch must already have been programmed before this function is called.
 */
Status_t
sm_setup_switches_lrdr_wave_discovery_order(Topology_t * topop, int rebalance,
											int routing_needed)
{
	SwitchList_t *swlist_head = NULL, *sw;
	Status_t status = FERROR;

	if (sm_config.sm_debug_routing && topology_passcount)
		IB_LOG_INFINI_INFO_FMT(__func__, "rebalance %d routing_needed %d", rebalance, routing_needed);

	Node_t *nodep;
	/* Switches are added to the switch linked list as they are discovered. Traversing the list 
	   of switches will traverse them in the order they were discovered. */
	for_all_switch_nodes(sm_topop, nodep) {
		/* Get list of all switches connected to this switch, which we have not yet initialized */
		status = sm_get_uninit_connected_switch_list(sm_topop, nodep, &swlist_head);

		if (status != VSTATUS_OK) {
			IB_LOG_INFINI_INFO_FMT(__func__,
								   "failed to get list of child switches for switch " FMT_U64,
								   nodep->nodeInfo.NodeGUID);
			if (swlist_head) {
				sm_delete_switch_list(swlist_head);
			}
			return status;
		}

		if (!swlist_head)
			continue;
#if 0
		IB_LOG_INFINI_INFO_FMT(__func__,
							   "child sw list for switch " FMT_U64, nodep->nodeInfo.NodeGUID);
		for_switch_list_switches(swlist_head, sw) {
			IB_LOG_INFINI_INFO_FMT(__func__,
								   "switch " FMT_U64, sw->switchp->nodeInfo.NodeGUID);
		}
#endif

		/* First initialize port 0 of switch and setup minimal LFTs/HFTs if routing is required */
		if ((status =
			 sm_prep_switch_layer_LR_DR(sm_topop, nodep, swlist_head,
										rebalance)) != VSTATUS_OK) {
		// TODO sm_prep_switch_layer_LR_DR() already prints error messages saying
		// whether it's doing LR or DR, LFT or HFT, etc. Do we really need to
		// recap that here, esp if sm_prep_switch_layer...() details change
		// such that this message is no longer accurate?
				IB_LOG_INFINI_INFO_FMT(__func__,
									   "Basic %s programming using LR/DR SMPs "
									   "failed for switches connected to " FMT_U64 " status %d",
									   sm_fwd_table_type_str(sm_topop),
									   nodep->nodeInfo.NodeGUID, status);
			sm_delete_switch_list(swlist_head);
			return status;
		}

		if (routing_needed) {
			/* Setup full LFT/HFT routing */
			if ((status =
				 sm_routing_route_switch_LR(sm_topop, swlist_head, rebalance)) != VSTATUS_OK) {
				IB_LOG_INFINI_INFO_FMT(__func__,
									   "Full %s programming failed for switches connected to "
									   FMT_U64 " status %d",
									   sm_fwd_table_type_str(sm_topop),
									   nodep->nodeInfo.NodeGUID, status);
				sm_delete_switch_list(swlist_head);
				return status;
			}
		}

		for_switch_list_switches(swlist_head, sw) {
			sw->switchp->initDone = 1;
		}
		sm_delete_switch_list(swlist_head);
	}

	return status;
}


/*
 * Uses LR/DR MADs to perform the initial setup of a switch. Calls sm_routing_prep_new_switch() and sm_initialize_port().
 */
Status_t
sm_initialize_switch_LR_DR(Topology_t * topop, Node_t * nodep, Port_t *parent_swportp,
						   uint8_t parent_portno, int routing_needed)
{
	Status_t status;
	Port_t *portp;
	uint8_t last_hop_path[2];
	uint8_t *path;
	SmpAddr_t addr;
	STL_LID parent_switch_lid = (parent_swportp) ? parent_swportp->portData->lid : 0;

	portp = sm_get_port(nodep, 0);

	if (!sm_valid_port(portp)) {
		IB_LOG_WARN_FMT(__func__, "Failed to get Port 0 of Switch " FMT_U64,
						nodep->nodeInfo.NodeGUID);
		return VSTATUS_BAD;
	}
	if (portp->state == IB_PORT_DOWN) {
		IB_LOG_WARN_FMT(__func__, "Switch port down Switch %s " FMT_U64,
						sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID);
		return VSTATUS_BAD;
	}

	/* If parent_switch_lid is provided, then do a one hop DR from that switch. In case of ESM, 
	   when parent_switch_lid = sm_lid, then its just a one hop from the local switch, so just
	   do a one hop pure DR instead of sending a mixed LR-DR SMP to the local switch with
	   LRH:SLID = LRH:DLID (which S20 does not seem to handle well) */
	if (parent_switch_lid && (parent_switch_lid != sm_lid) &&
		sm_is_lr_usable(topop, sm_lid, parent_swportp) &&
		!topop->routingModule->funcs.requires_dr(topop, nodep)) {
		// IB_LOG_INFINI_INFO_FMT(__func__, "init port %d with LR/DR for node guid
		// "FMT_U64,portp->index, nodep->nodeInfo.NodeGUID);
		/* more than one hop, do LR-DR mix */
		last_hop_path[0] = 1;
		last_hop_path[1] = parent_portno;
		path = last_hop_path;
		SMP_ADDR_SET_LRDR(&addr, path, sm_lid, parent_switch_lid);
	} else {
		path = PathToPort(nodep, portp);
		SMP_ADDR_SET_DR(&addr, path);
	}

	if (routing_needed) {
		if ((status =
			sm_routing_prep_new_switch(topop, nodep, &addr)) != VSTATUS_OK) {
			IB_LOG_INFINI_INFO_FMT(__func__,
								   "Basic %s programming failed for switch " FMT_U64,
								   sm_fwd_table_type_str(topop),
								   nodep->nodeInfo.NodeGUID);
			return status;
		}
	}

        // sm_initialize_port called with NULL psc and NULL fd for now.  Once switch programming is performed in parallel, the NULL will be replaced
	// with the psc specific mai->fd.
	if ((status = sm_initialize_port(NULL, NULL, topop, nodep, portp, &addr)) != VSTATUS_OK) {
		IB_LOG_INFINI_INFO_FMT(__func__,
							   "Port 0 initialization failed for switch %s " FMT_U64,
							   sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID);
	}
	return status;
}


Status_t
sm_initialize_port_LR_DR(ParallelSweepContext_t *psc, SmMaiHandle_t *fd, Topology_t * topop, Node_t * nodep, Port_t * portp)
{
	Port_t *neighborPortp, *swportp;
	Node_t *neighborNodep;
	uint8_t *path;
	Status_t status;
	int retry_count;
	Node_t *swnodep;
	uint8_t last_hop_path[3];
	STL_LID slid;

	path = PathToPort(nodep, portp);
	if (path[0] <= 1 || topop->routingModule->funcs.requires_dr(topop, nodep)) {
		/* just one hop, do a DR or switch requires DR */
		// IB_LOG_INFINI_INFO_FMT(__func__, "init port %d with DR for node
		// guid "FMT_U64, portp->index, nodep->nodeInfo.NodeGUID);
		SmpAddr_t addr = SMP_ADDR_CREATE_DR(path);
		status = sm_initialize_port(psc, fd, topop, nodep, portp, &addr);
	} else {
		// IB_LOG_INFINI_INFO_FMT(__func__, "init port %d with LR/DR for
		// node guid "FMT_U64,portp->index, nodep->nodeInfo.NodeGUID);
		/* more than one hop, do LR-DR mix */
		slid = sm_lid;
		if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH && portp->index != 0) {
			swportp = sm_get_port(nodep, 0);
			if (!sm_valid_port(swportp)) {
				IB_LOG_WARN_FMT(__func__,
								"Failed to get Port 0 of Switch " FMT_U64,
								nodep->nodeInfo.NodeGUID);
				return VSTATUS_BAD;
			}
			swnodep = nodep;
		} else {
			neighborPortp = sm_find_port(topop, portp->nodeno, portp->portno);
			if (!sm_valid_port(neighborPortp)) {
			IB_LOG_WARN_FMT(__func__,
							"Failed to get peer port for port %d"FMT_PN" of Node " FMT_U64,
							portp->index, sm_GetLogPortName(portp), nodep->nodeInfo.NodeGUID);

				return VSTATUS_BAD;
			}
			neighborNodep = sm_find_port_node(topop, neighborPortp);
			if (!neighborNodep) {
				IB_LOG_WARN_FMT(__func__,
								"Failed to get peer node for port %d"FMT_PN" of Node " FMT_U64,
								portp->index, sm_GetLogPortName(portp), nodep->nodeInfo.NodeGUID);
				return VSTATUS_BAD;
			}
			swportp = sm_get_port(neighborNodep, 0);
			if (!sm_valid_port(swportp)) {
				IB_LOG_WARN_FMT(__func__,
								"Failed to get Port 0 of Switch " FMT_U64,
								neighborNodep->nodeInfo.NodeGUID);
				return VSTATUS_BAD;
			}
			swnodep = neighborNodep;
		}
#if 0
		IB_LOG_INFINI_INFO_FMT(__func__,
							   "curr portno %d" FMT_PN " lid 0x%x dlid 0x%x node Guid " FMT_U64, portp->index,
							   sm_GetLogPortName(portp), portp->portData->lid, tp->dlid, nodep->nodeInfo.NodeGUID);
#endif

		retry_count = 0;
		do {
			if ((sm_is_lr_usable(topop, sm_lid, swportp)) &&
				(!swnodep->noLRDRSupport && (retry_count < (SmaEnableLRDR_MAX_RETRIES - 1)))) {
				if (retry_count > 0) {
					IB_LOG_INFINI_INFO_FMT(__func__,
										   "Retrying initialization of port %d"FMT_PN" of node " FMT_U64
										   " with mixed LR-DR SMPs", portp->index,
										   sm_GetLogPortName(portp), nodep->nodeInfo.NodeGUID);
				}
				path = sm_set_last_hop_path(nodep, portp, last_hop_path);
				SmpAddr_t addr = SMP_ADDR_CREATE_LRDR(path, slid, swportp->portData->lid);
				status = sm_initialize_port(psc, fd, topop, nodep, portp, &addr);
			} else {
				if (retry_count > 0) {
					/* Last attempt, fall back to using pure DR */
					IB_LOG_INFINI_INFO_FMT(__func__,
										   "Port initialization of port %d"FMT_PN" of node " FMT_U64
										   " with mixed LR-DR SMPs failed, retrying with pure DR SMPs",
										   portp->index, sm_GetLogPortName(portp), nodep->nodeInfo.NodeGUID);
				}
				path = PathToPort(nodep, portp);
				SmpAddr_t addr = SMP_ADDR_CREATE_DR(path);
				status = sm_initialize_port(psc, fd, topop, nodep, portp, &addr);
				if (status == VSTATUS_OK && !swnodep->noLRDRSupport) {
					/* Succeeded with pure DR SMP */
					swnodep->noLRDRSupport = 1;	// mark the parent switch as not supporting LR
												// DR
					IB_LOG_INFINI_INFO_FMT(__func__,
										   "switch " FMT_U64
										   " does not support initialization of its connected ports with mixed LR-DR SMPs.",
										   swnodep->nodeInfo.NodeGUID);
					IB_LOG_INFINI_INFO_FMT(__func__,
										   "All nodes connected to switch " FMT_U64
										   " will be initialized with pure DR SMPs",
										   swnodep->nodeInfo.NodeGUID);
				}
			}
			retry_count++;
		} while (status != VSTATUS_OK && retry_count < SmaEnableLRDR_MAX_RETRIES);

	}

	return status;
}

// -------------------------------------------------------------------------- //

void sm_portinfo_nop_init(STL_PORT_INFO *pi)
{
	/* Set the "No change" attributes. */
	pi->PortStates.s.PortState = IB_PORT_NOP;
	pi->PortStates.s.PortPhysicalState = IB_PORT_PHYS_NOP;
	pi->LinkSpeed.Active = STL_LINK_SPEED_NOP;
	pi->LinkWidth.Active = STL_LINK_WIDTH_NOP;
	pi->s4.OperationalVL = 0;
}
Status_t
sm_get_CapabilityMask(SmMaiHandle_t *fd, uint8_t port, uint32_t * value)
{
	uint8_t path[8];
	Status_t status;
	STL_PORT_INFO portInfo;

	IB_ENTER(__func__, port, value, 0, 0);

	memset((void *) path, 0, 8);
	SmpAddr_t addr = SMP_ADDR_CREATE_DR(path);
//
//  Get the capabilityMask in the STL_PORT_INFO on our port.
//
	status = SM_Get_PortInfo(fd, (1 << 24) | port, &addr, &portInfo);
	if (status != VSTATUS_OK) {
		IB_EXIT(__func__, status);
		return (status);
	}

	*value = portInfo.CapabilityMask.AsReg32;

	IB_EXIT(__func__, VSTATUS_OK);
	return (VSTATUS_OK);
}

Status_t
sm_set_CapabilityMask(SmMaiHandle_t *fd, uint8_t port, uint32_t value)
{
	uint8_t path[8];
	Status_t status;
	STL_PORT_INFO portInfo;

	IB_ENTER(__func__, port, value, 0, 0);

	memset((void *) path, 0, 8);
	SmpAddr_t addr = SMP_ADDR_CREATE_DR(path);
//
//  Set the capabilityMask in the STL_PORT_INFO on our port.
//
	status = SM_Get_PortInfo(fd, (1 << 24) | port, &addr, &portInfo);
	if (status != VSTATUS_OK) {
		IB_LOG_INFINI_INFORC("can't get STL_PORT_INFO rc:", status);
		IB_EXIT(__func__, status);
		return (status);
	}

	// Set the "No change" attributes.
	sm_portinfo_nop_init(&portInfo);

	portInfo.CapabilityMask.AsReg32 = value;

	status = SM_Set_PortInfo(fd, (1 << 24) | port, &addr, &portInfo,
		(portInfo.M_Key == 0) ? sm_config.mkey : portInfo.M_Key, NULL);
	if (status != VSTATUS_OK) {
		IB_LOG_INFINI_INFORC("can't set STL_PORT_INFO rc:", status);
		IB_EXIT(__func__, status);
		return (status);
	}

	IB_EXIT(__func__, VSTATUS_OK);
	return (VSTATUS_OK);
}

Status_t
sm_update_cableinfo(ParallelSweepContext_t *psc, SmMaiHandle_t *fd, Topology_t * topop, Node_t * nodep, Port_t * portp)
{
	IB_ENTER(__func__, topop, nodep, portp, 0);

	Status_t status = VSTATUS_NOSUPPORT;
	Port_t *dstportp = portp;
	SmpAddr_t addr;


	if (!sm_Port_t_IsCableInfoSupported(portp))
		goto fail;

	if (portp->state < IB_PORT_ARMED) {
		status = VSTATUS_BAD;
		goto fail;
	}

	if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {
		Port_t *swportp;
		swportp = sm_get_port(nodep, 0);

		if (!sm_valid_port(swportp)) {
			IB_LOG_WARN_FMT(__func__, "Failed to get Port 0 of Switch " FMT_U64,
							nodep->nodeInfo.NodeGUID);
			status = VSTATUS_BAD;
			goto fail;
		}
		dstportp = swportp;
	}

	const int CiStartSeg = 2;
	const int CiSegCount = 2;

	if (!portp->portData->cableInfo) {
		portp->portData->cableInfo = sm_CableInfo_init();

		if (!portp->portData->cableInfo) {
			IB_LOG_ERROR_FMT(__func__, "Failed to allocate memory for CableInfo");
			status = VSTATUS_BAD;
			goto fail;
		}
	}

	STL_CABLE_INFO *outCi = (STL_CABLE_INFO *) portp->portData->cableInfo->buffer;

	smp_addr_set_stl_lr(topop, sm_lid, dstportp->portData->lid, dstportp, &addr);

	uint32_t madStatus;

	psc_unlock(psc);
	status = SM_Get_CableInfo(fd, portp->index, CiStartSeg, CiSegCount, &addr, outCi, &madStatus);
	psc_lock(psc);

	if (status != VSTATUS_OK) {
		if (madStatus == MAD_STATUS_UNSUPPORTED_METHOD || madStatus == MAD_STATUS_INVALID_ATTRIB) {
			status = VSTATUS_NOSUPPORT;
		} else {
			IB_LOG_WARN_FMT(__func__,
							"Cannot get CableInfo for node %s nodeGuid " FMT_U64
							" port %d"FMT_PN" status=%d madStatus %d", sm_nodeDescString(nodep),
							nodep->nodeInfo.NodeGUID, portp->index, sm_GetLogPortName(portp), status, madStatus);
			status = sm_popo_port_error(&sm_popo, topop, portp, status);
		}
		goto fail;
	}

	IB_EXIT(__func__, status);

	return status;

  fail:

	if (portp->portData->cableInfo) {
		sm_CableInfo_free(portp->portData->cableInfo);
		portp->portData->cableInfo = NULL;
	}

	IB_EXIT(__func__, status);
	return status;
}

/**
	sm_get_node_port_states will send Get(PortStateInfo) to nodep.
	If path is provided DR packets will be used and portp can be NULL.
	If path is NULL, LR packets will be used and portp must contain a valid port with valid DLID.

	@param psi On success, it is set to a valid PortStateInfo buffer which
		must be freed. Buffer is length 1 for HFIs and NumPorts+1 for switches.
*/
Status_t
sm_get_node_port_states(SmMaiHandle_t * fd, Topology_t * topop, Node_t * nodep,
	Port_t * portp, uint8_t* path, STL_PORT_STATE_INFO ** psi,
	ParallelSweepContext_t *psc) 
{
	Status_t status = VSTATUS_OK;
	uint32_t numPackets = 1;
	uint32_t numPSIs = 1;
	uint32_t amod;
	Port_t *dstportp = portp;
	int i;
	STL_PORT_STATE_INFO *portStateInfo = NULL;
	uint32_t maxPSIsPerPacket = STL_MAX_PAYLOAD_SMP_DR / sizeof(STL_PORT_STATE_INFO);
	SmpAddr_t addr;

	IB_ENTER(__func__, topop, nodep, portp, 0);

	if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {

		numPSIs = nodep->nodeInfo.NumPorts + 1;
		// Calculate the number of packets to send for this switch
		if(numPSIs > maxPSIsPerPacket) {
			numPackets = numPSIs / maxPSIsPerPacket;

			if((numPSIs % maxPSIsPerPacket) != 0)
				numPackets += 1;
		}
	} else {
		numPackets = 1;
		numPSIs = 1;
	}

	if (psi) *psi = 0;

	// Allocate and clear space for all the port states
	status = vs_pool_alloc(&sm_pool, sizeof(STL_PORT_STATE_INFO) * numPSIs, (void*) &portStateInfo);
	if(status != VSTATUS_OK) {
		IB_LOG_ERROR_FMT(__func__, "can't malloc portStateInfo status=%d", status);
		goto done;
	}
	memset(portStateInfo, 0, sizeof(STL_PORT_STATE_INFO) * numPSIs);

	if (! path) {
		if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {
			Port_t *swportp;
			swportp = sm_get_port(nodep, 0);
			if (!sm_valid_port(swportp)) {
				IB_LOG_WARN_FMT(__func__, "Failed to get Port 0 of Switch " FMT_U64,
								nodep->nodeInfo.NodeGUID);
				status = VSTATUS_BAD;
				goto done;
			}
			dstportp = swportp;
		}
	}

	// Send out the PortStateInfo packets
	for(i = 0; i < numPackets; i++) {
		if(nodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {
			if(i == numPackets - 1)
				amod = ((numPSIs % maxPSIsPerPacket) << 24) | (i * maxPSIsPerPacket);
			else
				amod = (maxPSIsPerPacket << 24) | (i * maxPSIsPerPacket);
		} else {
			// Node is an HFI, so we're doing this only for the port given as an arg
			amod = (numPSIs % maxPSIsPerPacket) << 24;
		}

		if(path) {
			SMP_ADDR_SET_DR(&addr, path);
		} else {
			smp_addr_set_stl_lr(topop, sm_lid, dstportp->portData->lid, dstportp, &addr);
		}

		psc_unlock(psc);
		status = SM_Get_PortStateInfo(fd, amod, &addr,
			(portStateInfo + (maxPSIsPerPacket * i)));
		psc_lock(psc);
		if(status != VSTATUS_OK) {
			IB_LOG_WARN_FMT(__func__,
				"Cannot get PORT_STATE_INFO for node %s nodeGuid " FMT_U64 " status=%d",
				sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID, status);
			goto done;
		}
	}

done:
	if (status != VSTATUS_OK && portStateInfo) {
		vs_pool_free(&sm_pool, portStateInfo);
		portStateInfo = NULL;
	}

	if (psi) *psi = portStateInfo;

	if(status == VSTATUS_OK)
		sm_popo_update_node_port_states(&sm_popo, nodep, portStateInfo);

	IB_EXIT(__func__, status);
	return status;
}

/**
	Sends a Set(PortStateInfo) to take portStates from srcState to dstState.

	If no ports are in the srcState state or the Set fails, *psi == NULL.

	On success, *psi points to the response buffer.  Buffer is length 1 for
	HFIs and NumPorts+1 for switches.
*/
Status_t
sm_set_node_port_states(SmMaiHandle_t *fd, Topology_t * topop, Node_t * nodep,
	Port_t * portp, uint8_t* path, uint32_t srcState, uint32_t dstState,
	OPTIONAL OUT STL_PORT_STATE_INFO ** psi)
{
	Status_t status = VSTATUS_OK;
	uint32_t numPackets = 1;
	uint32_t numPSIs = 1;
	uint32_t amod;
	int i;
	STL_PORT_STATE_INFO *portStateInfo = NULL;
	Port_t *dstportp = portp;
	uint32_t maxPSIsPerPacket = (path ? STL_MAX_PAYLOAD_SMP_DR : STL_MAX_PAYLOAD_SMP_LR) / sizeof(STL_PORT_STATE_INFO);
	SmpAddr_t addr;

	IB_ENTER(__func__, topop, nodep, 0, 0);

	// Get the dlid of the node we need to talk to
	if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {
		Port_t *swportp;
		swportp = sm_get_port(nodep, 0);
		if (!sm_valid_port(swportp)) {
			IB_LOG_WARN_FMT(__func__,
				"Failed to get port 0 of node %s nodeGuid " FMT_U64,
				sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID);
			goto done;
		}
		dstportp = swportp;

		numPSIs = nodep->nodeInfo.NumPorts + 1;
		// Calculate the number of packets to send for this switch
		if(numPSIs > maxPSIsPerPacket) {
			numPackets = numPSIs / maxPSIsPerPacket;
			if((numPSIs % maxPSIsPerPacket) != 0)
				numPackets += 1;
		}
	}

	// Bring all armed ports to active
	Port_t * pp;
	for_all_ports(nodep, pp) {
		if (pp->state != srcState)
			continue;

		if(pp->portData->neighborQuarantined)
			continue;
	
		if (!portStateInfo) {
			// at least one valid port: allocate buffer
			size_t len = sizeof(STL_PORT_STATE_INFO) * numPSIs;
			status = vs_pool_alloc(&sm_pool, len, (void *)&portStateInfo);
			if(status != VSTATUS_OK) {
				IB_LOG_ERROR_FMT(__func__, "can't malloc portStateInfo: status=%u", status);
				goto done;
			}
			memset(portStateInfo, 0, len);
		}

		portStateInfo[pp->index].PortStates.s.PortState = dstState;
	}

	// no buffer?  nothing to do
	if (!portStateInfo)
		goto done;

	// Send out the PortStateInfo packets
	for(i = 0; i < numPackets; i++) {
		if(nodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {
			if(i == numPackets - 1)
				amod = ((numPSIs % maxPSIsPerPacket) << 24) | (i * maxPSIsPerPacket);
			else
				amod = (maxPSIsPerPacket << 24) | (i * maxPSIsPerPacket);
		} else {
			// Node is an HFI, so we're doing this only for the port given as an arg
			amod = ((numPSIs % maxPSIsPerPacket) << 24) | portp->index;
		}

		if(path) {
			SMP_ADDR_SET_DR(&addr, path);
		} else {
			smp_addr_set_stl_lr(topop, sm_lid, dstportp->portData->lid, dstportp, &addr);
		}
		
		status = SM_Set_PortStateInfo(fd, amod, &addr,
				portStateInfo + maxPSIsPerPacket * i, sm_config.mkey);

		if(status != VSTATUS_OK) {
			IB_LOG_WARN_FMT(__func__,
				"Cannot set PORT_STATE_INFO for node %s nodeGuid "FMT_U64": status=%u",
				sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID, status);
			goto done;
		}
	}

done:
	if (status != VSTATUS_OK && portStateInfo) {
		vs_pool_free(&sm_pool, portStateInfo);
		portStateInfo = NULL;
	}

	if (psi) *psi = portStateInfo;

	if(status == VSTATUS_OK)
		sm_popo_update_node_port_states(&sm_popo, nodep, portStateInfo);

	IB_EXIT(__func__, status);
	return status;
}

static STL_LID
sm_clear_lid(Port_t * portp)
{
	cl_map_item_t *it;

	if (!sm_valid_port(portp) || portp->portData->guid == 0)
		return STL_LID_RESERVED;

	it = cl_qmap_get(sm_GuidToLidMap, portp->portData->guid);
	if (it != cl_qmap_end(sm_GuidToLidMap)) {
		LidMap_t *lm = (LidMap_t*) cl_qmap_obj((cl_map_obj_t*)it);
		cl_qmap_remove_item(sm_GuidToLidMap, it);

		if (lm->missing) {
			sm_lidmap_remove_missing(lm->missing);
			vs_pool_free(&sm_pool, lm->missing);
			lm->missing = NULL;
		}

		STL_LID i = (lm - lidmap);
		sm_lid_release_owned_block(i, portp->portData->guid);
		for (; i <= STL_GET_UNICAST_LID_MAX(); ++i) {
			if (lidmap[i].guid != portp->portData->guid)
				break;

			if (sm_config.sm_debug_lid_assign) {
				IB_LOG_INFINI_INFO_FMT(__func__,
					"clear lid for port " FMT_U64 ": lid 0x%x",
					lidmap[i].guid, i);
			}

			lidmap[i].guid = 0;
			lidmap[i].pass = 0;
			lidmap[i].newNodep = NULL;
			lidmap[i].newPortp = NULL;
			memset(&lidmap[i].mapObj, 0, sizeof(lidmap[i].mapObj));
			lidmap[i].missing = NULL;
		}
	}

	portp->portData->lid = STL_LID_RESERVED;
	portp->portData->lmc = 0;
	portp->portData->portLidsEnd = 0;
	return STL_LID_RESERVED;
}

//
// Physically disables the specified port.
//
Status_t
sm_disable_port(Topology_t * topop, Node_t * nodep, Port_t * portp)
{
	Status_t status;
	STL_PORT_INFO portInfo;
	uint8_t *path;
	uint32_t amod = 0;

	IB_ENTER(__func__, nodep, portp, 0, 0);

	if (!sm_valid_port(portp) || portp->state <= IB_PORT_DOWN) {
		IB_LOG_WARN("disable failed: port is down or invalid", 0);
		IB_EXIT(__func__, VSTATUS_BAD);
		return VSTATUS_BAD;
	}

	path = PathToPort(nodep, portp);

	portInfo = portp->portData->portInfo;
	portInfo.PortStates.s.PortState = IB_PORT_NOP;
	portInfo.PortStates.s.PortPhysicalState = IB_PORT_PHYS_DISABLED;

	amod = portp->index;
	SmpAddr_t addr = SMP_ADDR_CREATE_DR(path);
	status = SM_Set_PortInfo(fd_topology, (1 << 24) | amod, &addr, &portInfo,
		(portInfo.M_Key == 0) ? sm_config.mkey : portInfo.M_Key, NULL);
	if (status != VSTATUS_OK) {
		IB_LOG_WARN_FMT(__func__,
						"Failed to set portinfo for node %s guid " FMT_U64
						" node index %d port index %d"FMT_PN, sm_nodeDescString(nodep),
						nodep->nodeInfo.NodeGUID, nodep->index, portp->index, sm_GetLogPortName(portp));
		IB_EXIT(__func__, status);
		return (status);
	}

	portp->portData->portInfo = portInfo;
	sm_popo_update_port_state(&sm_popo, portp, &portp->portData->portInfo.PortStates);
	if (sm_config.mkey && sm_config.mkey != portInfo.M_Key) {
		IB_LOG_WARN_FMT(__func__,
						"Node %s [" FMT_U64 "] port[%d]"FMT_PN" returned MKEY[" FMT_U64 "] when MKEY["
						FMT_U64 "] was requested!", sm_nodeDescString(nodep),
						nodep->nodeInfo.NodeGUID, portp->index, sm_GetLogPortName(portp), portInfo.M_Key, sm_config.mkey);
	}

	sm_mark_link_down(topop, portp);

	IB_EXIT(__func__, VSTATUS_OK);
	return VSTATUS_OK;
}

//
//sm_bounce_all_switch_ports: 
//This function will request the PSI from a switch, and if it finds
// and active ports it will then send PSI to bounce them. If path is not null
// DR MADs will be used, otherwise the dlid in portp will be used.
//
Status_t 
sm_bounce_all_switch_ports(SmMaiHandle_t * fd, Topology_t *topop, Node_t *nodep,
	Port_t *portp, uint8_t *path, ParallelSweepContext_t *psc) {

	Status_t status;
	int needBounce = 0;
	int i;
	STL_PORT_STATE_INFO *portStateInfo = NULL;
	SmpAddr_t addr;


	IB_ENTER(__func__, nodep, portp, path, 0);


	if((portp == NULL && path == NULL) || nodep == NULL)
		return VSTATUS_BAD;

	if(nodep->nodeInfo.NodeType != NI_TYPE_SWITCH)
		return VSTATUS_BAD;

	status = sm_get_node_port_states(fd, topop, nodep, portp, path,
		&portStateInfo, psc);
	if(status != VSTATUS_OK) {
		IB_LOG_WARN_FMT(__func__, "Unable to get PortStateInfo information "
			"for switch %s. Status: %d", sm_nodeDescString(nodep), status);
		goto bail;
	}

	for(i=0; i < nodep->nodeInfo.NumPorts + 1; i++) {
		uint8_t portState = portStateInfo[i].PortStates.s.PortState;
		memset(&portStateInfo[i], 0, sizeof(STL_PORT_STATE_INFO));
		if(i != 0 && portState > IB_PORT_INIT) {
			needBounce = 1;
			portStateInfo[i].PortStates.s.PortPhysicalState = IB_PORT_PHYS_POLLING;
		}
	}
	
	if(needBounce) {
		//@TODO This should be refactored to just call sm_set_node_port_states
		uint32_t numPackets = 1;
		uint32_t numPSIs;
		int32_t amod;
		Port_t *swportp;
		int32_t maxPSIsPerPacket = STL_MAX_PAYLOAD_SMP_DR / sizeof(STL_PORT_STATE_INFO);

		numPSIs = nodep->nodeInfo.NumPorts + 1;
		// Calculate the number of packets to send for this switch
		if(numPSIs > maxPSIsPerPacket) {
			numPackets = numPSIs / maxPSIsPerPacket;

			if((numPSIs % maxPSIsPerPacket) != 0)
				numPackets += 1;
		}

		if (! path) {
			swportp = sm_get_port(nodep, 0);
			if (!sm_valid_port(swportp)) {
				IB_LOG_WARN_FMT(__func__, "Failed to get Port 0 of Switch " FMT_U64,
						nodep->nodeInfo.NodeGUID);
				status =  VSTATUS_BAD;
				goto bail;
			}
		}

		// Send out the PortStateInfo packets
		for(i = 0; i < numPackets; i++) {
			if(i == numPackets - 1)
				amod = ((numPSIs % maxPSIsPerPacket) << 24) | (i * maxPSIsPerPacket);
			else
				amod = (maxPSIsPerPacket << 24) | (i * maxPSIsPerPacket);
	
			if(path) {//use DR mad
				SMP_ADDR_SET_DR(&addr, path);
			}else {//use LR Mad
				smp_addr_set_stl_lr(topop, sm_lid, swportp->portData->lid, swportp, &addr);
			}

			status = SM_Set_PortStateInfo(fd_topology, amod, &addr, (portStateInfo + (maxPSIsPerPacket * i)), sm_config.mkey);

			if(status != VSTATUS_OK) {
				IB_LOG_WARN_FMT(__func__,
								"Cannot set PORT_STATE_INFO for node %s nodeGuid " FMT_U64 " status=%d",
								sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID, status);
				IB_EXIT(__func__, status);
				goto bail;
			}
		}
	}


bail:

	if(portStateInfo != NULL) 
		vs_pool_free(&sm_pool, portStateInfo);	

	IB_EXIT(__func__, status);
	return status;

}


/* For STL gen 1 it is advised to only bounce a link from the switch side
 *	sm_bounce_link will always bounce from switch side and return error
 * if neither side of link is switch.
 */


Status_t
sm_bounce_link(Topology_t * topop, Node_t * nodep, Port_t * portp)
{
	Port_t *swportp;
	Node_t *swnodep;
	Status_t retval;
	IB_ENTER(__func__, nodep, portp, 0, 0);

	if(nodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {
		swportp = portp;
		swnodep = nodep;
	} else {
		/* 
		 *  find the other side of the cable.
		 */
		swportp = sm_find_port(topop, portp->nodeno, portp->portno);
		if(swportp == NULL) {
			IB_EXIT(__func__, VSTATUS_BAD);
			return VSTATUS_BAD;
		}
		
		swnodep = swportp->portData->nodePtr;
		if((!swnodep) || (swnodep->nodeInfo.NodeType == NI_TYPE_CA)) {
			IB_EXIT(__func__, VSTATUS_BAD);
			return VSTATUS_BAD;	
		}
	}
	retval = sm_bounce_port(topop, swnodep, swportp);

	IB_EXIT(__func__, retval);
	return(retval);
}

Status_t
sm_bounce_port(Topology_t * topop, Node_t * nodep, Port_t * portp)
{
	Status_t status;
	STL_PORT_INFO portInfo;
	uint8_t *path;
	uint32_t amod = 0;

	IB_ENTER(__func__, nodep, portp, 0, 0);

	if (!sm_valid_port(portp) || portp->state < IB_PORT_DOWN) {
		IB_LOG_WARN("enable failed: port invalid or down", 0);
		IB_EXIT(__func__, VSTATUS_BAD);
		return VSTATUS_BAD;
	}

	if(nodep->nodeInfo.NodeType == NI_TYPE_CA && sm_topop->num_sws > 0){
		IB_LOG_WARN("Ignoring attempt to bounce HFI Port.",0);
		IB_EXIT(__func__, VSTATUS_BAD);
		return VSTATUS_BAD;
	}

	path = PathToPort(nodep, portp);

	portInfo = portp->portData->portInfo;
	portInfo.PortStates.s.PortState = IB_PORT_NOP;
	portInfo.PortStates.s.PortPhysicalState = IB_PORT_PHYS_POLLING;

	amod = portp->index;
	SmpAddr_t addr = SMP_ADDR_CREATE_DR(path);
	status = SM_Set_PortInfo(fd_topology, (1 << 24) | amod, &addr, &portInfo,
		(portInfo.M_Key == 0) ? sm_config.mkey : portInfo.M_Key, NULL);
	if (status != VSTATUS_OK) {
		IB_LOG_WARN_FMT(__func__,
			"Failed to set portinfo for node %s guid " FMT_U64
			" node index %d port index %d"FMT_PN, nodep->nodeDesc.NodeString,
			nodep->nodeInfo.NodeGUID, nodep->index, portp->index, sm_GetLogPortName(portp));
		IB_EXIT(__func__, status);
		return (status);
	}

	portp->portData->portInfo = portInfo;
	sm_popo_update_port_state(&sm_popo, portp, &portp->portData->portInfo.PortStates);
	if (sm_config.mkey && sm_config.mkey != portInfo.M_Key) {
		IB_LOG_WARN_FMT(__func__,
			"Node %s [" FMT_U64 "] port[%d]"FMT_PN" returned MKEY[" FMT_U64 "] when MKEY["
			FMT_U64 "] was requested!", nodep->nodeDesc.NodeString,
			nodep->nodeInfo.NodeGUID, portp->index, sm_GetLogPortName(portp), portInfo.M_Key, sm_config.mkey);
	}

	sm_mark_link_down(topop, portp);

	IB_EXIT(__func__, VSTATUS_OK);
	return VSTATUS_OK;
}

/* Instead of always searching from the beginning of lid space, sm_find_lid_quick sets and uses
 * hints to remember from where it should start searching for a lid for a given lmc - sm_lmc_0
 * in case of no lmc, sm_lmc_e0 and sm_lmc for LMC of enhanced switch port 0 and LMC for FI ports
 * respectively.
 */
static STL_LID
sm_find_lid_quick(int lid_count)
{
	STL_LID lid1 = STL_LID_RESERVED, lid2, endLid = STL_GET_UNICAST_LID_MAX() - lid_count + 1, freeSpace;
	STL_LID freeLid, nextLid2;

	/* If freeLid hint is -1, then we have exhausted the lid space. For other cases, we should
	   start our search for free lid from the lid number indicated by the hint. */

	if (lid_count == 1) {
		if (sm_lmc_0_freeLid_hint == STL_LID_PERMISSIVE) {
			return STL_LID_RESERVED;
		}

		lid1 = sm_lmc_0_freeLid_hint;
	} else if ((lid_count == (1 << sm_config.lmc))) {
		if (sm_lmc_freeLid_hint == STL_LID_PERMISSIVE) {
			return STL_LID_RESERVED;
		}

		lid1 = sm_lmc_freeLid_hint;
	} else if (lid_count == (1 << sm_config.lmc_e0)) {
		if (sm_lmc_e0_freeLid_hint == STL_LID_PERMISSIVE) {
			return STL_LID_RESERVED;
		}
		lid1 = sm_lmc_e0_freeLid_hint;
	}

	/* Reset the hint depending on which lid number we are using, so that hint can be updated */
	if (lid1 == sm_lmc_0_freeLid_hint)
		sm_lmc_0_freeLid_hint = 0;
	if (lid1 == sm_lmc_e0_freeLid_hint)
		sm_lmc_e0_freeLid_hint = 0;
	if (lid1 == sm_lmc_freeLid_hint)
		sm_lmc_freeLid_hint = 0;

	freeLid = 0;
	for (; lid1 <= endLid; lid1 += lid_count) {
		nextLid2 = lid1 + lid_count;
		if (sm_lid_free(lid1)) {
			for (lid2 = lid1 + 1; lid2 < nextLid2; ++lid2) {
				if (!sm_lid_free(lid2)) {
					/* We didn't find the required space, but note the space we did find for
					   the next time we need to search. */
					freeSpace = lid2 - lid1;

					if ((freeSpace >= 1) && !sm_lmc_0_freeLid_hint)
						sm_lmc_0_freeLid_hint = lid1;

					if ((freeSpace >= (1 << sm_config.lmc_e0)) && !sm_lmc_e0_freeLid_hint)
						sm_lmc_e0_freeLid_hint = lid1;

					if ((freeSpace >= (1 << sm_config.lmc)) && !sm_lmc_freeLid_hint)
						sm_lmc_freeLid_hint = lid1;

					break;
				}
			}

			if (lid2 >= nextLid2) {
				// Found free lid
				freeLid = lid1;
				break;
			}
		}
	}

	if (!freeLid) {
		/* We could not find the required lid space */
		/* Set the hint to STL_LID_PERMISSIVE (0xffffffff), to indicate we have exhausted the lid space */
		if (!sm_lmc_0_freeLid_hint)
			sm_lmc_0_freeLid_hint = STL_LID_PERMISSIVE;
		if (!sm_lmc_e0_freeLid_hint)
			sm_lmc_e0_freeLid_hint = STL_LID_PERMISSIVE;
		if (!sm_lmc_freeLid_hint)
			sm_lmc_freeLid_hint = STL_LID_PERMISSIVE;
		return STL_LID_RESERVED;
	}

	/* Remember where we need to start our search for the next time */
	lid2 = lid1 + lid_count;

	if (!sm_lmc_0_freeLid_hint) {
		if (lid2 <= endLid)
			sm_lmc_0_freeLid_hint = lid2;
		else
			sm_lmc_0_freeLid_hint = STL_LID_PERMISSIVE;
	}

	/* LMC is in use, so make sure the lid hint is aligned to the required LMC values */

	if (!sm_lmc_e0_freeLid_hint) {
		if (sm_config.lmc_e0) {
			lid1 = 1 << sm_config.lmc_e0;
			if (lid2 % lid1) {
				lid2 = ((lid2 / lid1) + 1) * lid1;
			}
		}
		if (lid2 <= endLid)
			sm_lmc_e0_freeLid_hint = lid2;
		else
			sm_lmc_e0_freeLid_hint = STL_LID_PERMISSIVE;
	}

	if (!sm_lmc_freeLid_hint) {
		if (sm_config.lmc) {
			lid1 = 1 << sm_config.lmc;
			if (lid2 % lid1) {
				lid2 = ((lid2 / lid1) + 1) * lid1;
			}
		}
		if (lid2 <= endLid)
			sm_lmc_freeLid_hint = lid2;
		else
			sm_lmc_freeLid_hint = STL_LID_PERMISSIVE;
	}

	return freeLid;
}

static STL_LID
sm_find_next_lid(uint8_t lmc)
{

	STL_LID delta = 1 << sm_get_lid_path_bits(sm_topop, lmc); /* delta is the lid space we need to allocate */
	STL_LID endLid = STL_GET_UNICAST_LID_MAX() - delta + 1;

	// Try quick search first
	STL_LID lid1 = sm_find_lid_quick(delta);
	if (lid1 != STL_LID_RESERVED)
		return lid1;

	// Quick find based on previous hints failed, do an
	// exhaustive search over entire lid space.
	STL_LID freeLid;
	for (freeLid = delta; freeLid <= endLid; freeLid += delta) {
		STL_LID nextLid = freeLid + delta;
		for (lid1 = freeLid; lid1 < nextLid; ++lid1) {
			if (!sm_lid_free(lid1))
				break; // Space not big enough
		}

		if (lid1 >= nextLid)
			return freeLid;
	}

	// Last chance, recycle LIDs belonging to devices missing from
	// the fabric
	while (1) {
		int hasMore = sm_lidmap_pop_and_search(&lid1, delta);
		if (lid1 != STL_LID_RESERVED)
			return lid1;
		if (!hasMore)
			break;
	}

	static uint32_t lastMsgSweep = (uint32_t)(-1);

	if (topology_passcount != lastMsgSweep) {
		lastMsgSweep = topology_passcount;
		lid_space_exhausted = TRUE;
		IB_LOG_ERROR_FMT(__func__, "LID space exhausted, MaximumLID is 0x%x!", STL_GET_UNICAST_LID_MAX());
	}

	return STL_LID_RESERVED;
}

/*
 * Reclaim orphaned VPort LID reservations.  VPort LIDs are persistent and are
 * tracked in sm_GuidToLidMap (see sm_vport_set_lid), so they are recycled by
 * the missing-device reaper like physical-port LIDs.  This only clears slots
 * that carry guid != 0, no Port_t/Node_t, and are NOT in sm_GuidToLidMap, which
 * no other path would ever free.
 */
void
sm_reclaim_stale_vport_lids(void)
{
	static uint32_t lastReclaimPass = (uint32_t)(-1);
	STL_LID rl;

	if (!lidmap || !sm_GuidToLidMap ||
		lastReclaimPass == topology_passcount)
		return;
	lastReclaimPass = topology_passcount;

	for (rl = 1; rl <= STL_GET_UNICAST_LID_MAX(); ++rl) {
		if (lidmap[rl].guid != 0 &&
			lidmap[rl].newPortp == NULL &&
			lidmap[rl].newNodep == NULL &&
			cl_qmap_get(sm_GuidToLidMap, lidmap[rl].guid) ==
				cl_qmap_end(sm_GuidToLidMap)) {
			lidmap[rl].guid = 0;
			lidmap[rl].pass = 0;
			lidmap[rl].oldNodep = NULL;
			lidmap[rl].missing = NULL;
			memset(&lidmap[rl].mapObj, 0, sizeof(lidmap[rl].mapObj));
		}
	}
}

/*
 * Bind a VPort PortGUID to a single LID in the persistent lidmap and
 * sm_GuidToLidMap, the same way sm_set_lid() does for a physical port.
 * Because the binding lives in sm_GuidToLidMap it survives sweeps, VPort
 * disappearance (host reboot, port bounce) and is only released through the
 * missing-device recycling path when the LID space is exhausted.
 *
 * lidmap[lid].newNodep/newPortp are deliberately left NULL: a VPort has no
 * Port_t, and routing code (sm_setup_lft_deltas, sm_find_port_lid) relies on
 * that to treat VPort LIDs separately from physical-port LIDs.
 *
 * @return 1 if the LID was newly reserved, 0 if it was already reserved for
 *         @c guid, -1 if @c lid cannot be used for @c guid.
 */
static int
sm_vport_set_lid(STL_LID lid, Guid_t guid, Guid_t physGuid)
{
	cl_map_item_t *it;
	int newLid;

	if (!guid || lid < STL_LID_UNICAST_BEGIN ||
		lid > STL_GET_UNICAST_LID_MAX())
		return -1;

	if (lidmap[lid].guid != 0 && lidmap[lid].guid != guid)
		return -1;

	/* An SR-IOV block slot belongs to the VPorts of the block's PF only. */
	if (!sm_lid_resv_allows(lid, physGuid))
		return -1;

	/*
	 * A VPort that comes back after having been absent (host reboot, port
	 * bounce) keeps its LID but is reported as newly registered, like a new
	 * endnode, so its switch LFT entries are reprogrammed.  VPort LIDs have
	 * no Port_t/newNodep, so the LFT delta code would otherwise not flag the
	 * block that holds them.
	 */
	newLid = (lidmap[lid].guid == 0 || lidmap[lid].missing != NULL);

	/* The VPort is present, so it is no longer a recycling candidate. */
	if (lidmap[lid].missing) {
		sm_lidmap_remove_missing(lidmap[lid].missing);
		vs_pool_free(&sm_pool, lidmap[lid].missing);
		lidmap[lid].missing = NULL;
	}

	/* If the GUID was bound to a different LID, release that binding. */
	it = cl_qmap_get(sm_GuidToLidMap, guid);
	if (it != cl_qmap_end(sm_GuidToLidMap) &&
		it != &lidmap[lid].mapObj.item) {
		LidMap_t *old = (LidMap_t *)cl_qmap_obj((cl_map_obj_t *)it);

		cl_qmap_remove_item(sm_GuidToLidMap, it);
		if (old->missing) {
			sm_lidmap_remove_missing(old->missing);
			vs_pool_free(&sm_pool, old->missing);
			old->missing = NULL;
		}
		if (old->guid == guid) {
			old->guid = 0;
			old->pass = 0;
			old->oldNodep = NULL;
			old->newNodep = NULL;
			old->newPortp = NULL;
			memset(&old->mapObj, 0, sizeof(old->mapObj));
		}
	}

	if (cl_qmap_insert(sm_GuidToLidMap, guid, &lidmap[lid].mapObj.item) !=
		&lidmap[lid].mapObj.item)
		return -1;
	cl_qmap_set_obj(&lidmap[lid].mapObj, &lidmap[lid]);

	lidmap[lid].guid = guid;
	lidmap[lid].pass = topology_passcount + 1;
	lidmap[lid].missing = NULL;

	if (sm_config.sm_debug_lid_assign) {
		IB_LOG_INFINI_INFO_FMT(__func__,
			"%s lid for vport " FMT_U64 ": lid 0x%x",
			newLid ? "assign" : "keep", guid, lid);
	}

	return newLid;
}

/*
 * Return the LID a VPort should keep, or STL_LID_RESERVED if none is known.
 * Like a physical port, prefer the LID already bound to its PortGUID in
 * sm_GuidToLidMap (this is what keeps the LID stable across sweeps, port
 * bounces and host reboots).  If this SM has never seen the VPort (e.g. after
 * an SM restart or failover) adopt the LID the HCA still reports for it.
 */
static STL_LID
sm_vport_expected_lid(const VPort_t *vport)
{
	cl_map_item_t *it;

	it = cl_qmap_get(sm_GuidToLidMap, vport->vnodeInfo.PortGUID);
	if (it != cl_qmap_end(sm_GuidToLidMap)) {
		LidMap_t *lm = (LidMap_t *)cl_qmap_obj((cl_map_obj_t *)it);
		return (STL_LID)(lm - lidmap);
	}

	return vport->vportInfo.LID;
}

/*
 * How many address bits beyond the physical port's LMC range the aligned
 * search is allowed to widen the block.  With <Lmc>3</Lmc> the physical range
 * is 8 LIDs, so the search covers up to 8 << 6 = 512 LIDs.
 */
#ifndef SM_VPORT_ALIGN_EXTRA_BITS
#define SM_VPORT_ALIGN_EXTRA_BITS 6
#endif
/* Never scan more than 2^16 lidmap entries for one VPort. */
#define SM_VPORT_ALIGN_MAX_BITS 16

/*
 * Best-effort search for a free LID that keeps the HFI DLID/SLID check tight
 * (see _vport_compute_lid_check).  The check is a single ternary (value, mask)
 * pair whose mask clears every bit in which some VPort LID differs from the
 * physical LID; it is a superset filter that can admit LIDs of other ports and
 * its don't-care bits need not be contiguous.  A new VPort LID that differs
 * from the physical LID only in bits that are already don't-care adds nothing
 * to the admitted set, which is why the search stays inside the smallest
 * aligned block around the physical LID first.  Ports in SrIovDeviceGroup do
 * not use this search: their VPort n LID is the reserved slot base + n (see
 * sm_vport_block_slot).
 *
 * Start with the smallest block (2^k LIDs, k >= LMC) that contains the
 * physical LID and every VPort LID already assigned on this port, and take the
 * lowest free LID in it.  If that block is full, try the next larger aligned
 * block, up to SM_VPORT_ALIGN_EXTRA_BITS bits beyond the LMC range (or the
 * block the existing LIDs already force, if that is larger).
 *
 * Returns STL_LID_RESERVED when the physical LID is not known yet or no free
 * LID exists in range; the caller then falls back to the ordinary allocator,
 * which can yield a LID outside the block and a wider mask.  LIDs already
 * bound to a PortGUID, or adopted from the HCA, are never moved.  With the
 * default serial allocation the neighboring blocks usually belong to other
 * HFIs, so a free LID is only found where there is a gap beside the physical
 * range.
 */
static STL_LID
sm_vport_find_aligned_lid(const PortData_t *pd)
{
	uint32_t physLid = pd->lid;
	uint32_t maxLid = STL_GET_UNICAST_LID_MAX();
	uint32_t kmin = pd->lmc;
	uint32_t kmax;
	uint32_t k, v, l;

	if (physLid == STL_LID_RESERVED || physLid == STL_LID_PERMISSIVE ||
		physLid > maxLid)
		return STL_LID_RESERVED;

	/* Grow kmin until the block holds every VPort LID already assigned. */
	for (v = 0; v < pd->numVPorts; ++v) {
		const VPort_t *vp = &pd->vports[v];
		uint32_t diff;

		if (vp->vportIndex == 0 || !vp->guidValid ||
			vp->lid == STL_LID_RESERVED || vp->lid == STL_LID_PERMISSIVE ||
			vp->lid > maxLid)
			continue;
		diff = vp->lid ^ physLid;
		while (kmin < SM_VPORT_ALIGN_MAX_BITS && (diff >> kmin))
			++kmin;
	}

	kmax = pd->lmc + SM_VPORT_ALIGN_EXTRA_BITS;
	if (kmax < kmin)
		kmax = kmin;
	if (kmax > SM_VPORT_ALIGN_MAX_BITS)
		kmax = SM_VPORT_ALIGN_MAX_BITS;

	for (k = kmin; k <= kmax; ++k) {
		uint32_t base = physLid & ~((1U << k) - 1);
		uint32_t end = base + (1U << k);

		for (l = base; l < end && l <= maxLid; ++l) {
			if (l < STL_LID_UNICAST_BEGIN)
				continue;
			/*
			 * Entries of the port's own LMC range are already marked used.
			 * SR-IOV block slots are only handed out by index (see
			 * sm_vport_block_slot), never by this search.
			 */
			if (sm_lid_free(l))
				return (STL_LID)l;
		}
	}

	return STL_LID_RESERVED;
}

/*
 * SR-IOV LID block slot for VPort @c vportIndex of the physical port @c pd:
 * base + vportIndex when the port owns a reserved block (SrIovDeviceGroup)
 * and the index fits in it, else STL_LID_RESERVED.
 */
static STL_LID
sm_vport_block_slot(const PortData_t *pd, uint16_t vportIndex)
{
	if (vportIndex == 0 || vportIndex >= sm_config.sriov_lid_block_size ||
		!sm_lid_block_reserved(pd->lid) || lidmap[pd->lid].guid != pd->guid)
		return STL_LID_RESERVED;

	return pd->lid + vportIndex;
}

/*
 * Free block slot @c slot if it is still bound to a VPort PortGUID other than
 * @c guid that is not present in this sweep (e.g. a VF re-created with a new
 * GUID).  The slot is reserved for this PF's VPorts, so nobody else can need
 * it; the reservation bit itself stays set.
 */
static void
sm_vport_free_absent_slot(STL_LID slot, Guid_t guid)
{
	LidMap_t *lm = &lidmap[slot];
	Guid_t occupant = lm->guid;
	cl_map_item_t *it;

	if (occupant == 0 || occupant == guid || lm->newPortp || !sm_topop ||
		!sm_topop->vportMap ||
		cl_qmap_get(sm_topop->vportMap, occupant) != cl_qmap_end(sm_topop->vportMap))
		return;

	it = cl_qmap_get(sm_GuidToLidMap, occupant);
	if (it == &lm->mapObj.item)
		cl_qmap_remove_item(sm_GuidToLidMap, it);
	if (lm->missing) {
		sm_lidmap_remove_missing(lm->missing);
		vs_pool_free(&sm_pool, lm->missing);
	}
	lm->guid = 0;
	lm->pass = 0;
	lm->oldNodep = NULL;
	lm->newNodep = NULL;
	lm->newPortp = NULL;
	lm->missing = NULL;
	memset(&lm->mapObj, 0, sizeof(lm->mapObj));

	if (sm_config.sm_debug_lid_assign)
		IB_LOG_INFINI_INFO_FMT(__func__,
			"free SR-IOV block slot lid 0x%x held by absent vport " FMT_U64,
			slot, occupant);
}

/*
 * Assign a cached Annex A18.4 VPort LID without creating a physical Port_t.
 * VPort0 shares its physical port's LID; independent VPorts reserve a single
 * LMC-0 lidmap entry keyed by their unique VNodeInfo.PortGUID.  That entry is
 * kept in sm_GuidToLidMap so the LID is persistent, exactly like a physical
 * port's LID.
 */
Status_t
sm_vport_assign_lid(Node_t *nodep, Port_t *physPortp, VPort_t *vport,
	int *newLidCount)
{
	STL_LID lid;
	Guid_t guid;
	int rc;

	if (newLidCount)
		*newLidCount = 0;

	if (!physPortp || !physPortp->portData || !vport || !lidmap) {
		if (nodep && physPortp && vport)
			VPORT_LID_DBG(VPORT_LID_VP_FMT "LID not assigned: %s\n",
				VPORT_LID_VP_ARGS(nodep, physPortp, vport),
				!physPortp->portData ? "physical port has no port data" :
				"the SM LID map is not initialized");
		return VSTATUS_ILLPARM;
	}

	/* IBTA A18.4: VPort index zero mirrors the physical port. */
	if (vport->vportIndex == 0) {
		if (physPortp->portData->lid == STL_LID_RESERVED)
			VPORT_LID_DBG(VPORT_LID_VP_FMT "VPort 0 mirrors the physical port "
				"but the physical port has no LID yet (LID 0)\n",
				VPORT_LID_VP_ARGS(nodep, physPortp, vport));
		vport->lid = physPortp->portData->lid;
		vport->lmc = physPortp->portData->lmc;
		vport->dirty = 1;
		return VSTATUS_OK;
	}

	/* Pass two resolves LIDByVPortIndex after pass one populated its target. */
	if (!vport->lidRequired) {
		VPort_t *ref;

		if (!vport->lidByVPortIndex_valid ||
			vport->lidByVPortIndex >= physPortp->portData->numVPorts) {
			VPORT_LID_DBG(VPORT_LID_VP_FMT "LID not assigned: LIDRequired is "
				"clear and LIDByVPortIndex %s (%u, port has %u VPort index(es))\n",
				VPORT_LID_VP_ARGS(nodep, physPortp, vport),
				vport->lidByVPortIndex_valid ? "is out of range" :
				"was not read from the VPortInfo",
				(unsigned int)vport->lidByVPortIndex,
				(unsigned int)physPortp->portData->numVPorts);
			return VSTATUS_BAD;
		}

		ref = &physPortp->portData->vports[vport->lidByVPortIndex];
		if (!ref->guidValid || ref->lid == STL_LID_RESERVED) {
			VPORT_LID_DBG(VPORT_LID_VP_FMT "LID not assigned: it shares the LID "
				"of VPort index %u (LIDByVPortIndex), which %s\n",
				VPORT_LID_VP_ARGS(nodep, physPortp, vport),
				(unsigned int)vport->lidByVPortIndex,
				!ref->guidValid ? "was not discovered" : "has no LID");
			return VSTATUS_BAD;
		}

		vport->lid = ref->lid;
		vport->lmc = ref->lmc;
		return VSTATUS_OK;
	}

	guid = vport->vnodeInfo.PortGUID;
	if (!guid || !sm_GuidToLidMap) {
		VPORT_LID_DBG(VPORT_LID_VP_FMT "LID not assigned: %s\n",
			VPORT_LID_VP_ARGS(nodep, physPortp, vport),
			!guid ? "the VPortGUID is zero" :
			"the GUID to LID map is not initialized");
		return VSTATUS_BAD;
	}

	/* Never take over the LID binding of a real physical port. */
	if (sm_topop && sm_topop->portMap &&
		cl_qmap_get(sm_topop->portMap, guid) != cl_qmap_end(sm_topop->portMap)) {
		VPORT_LID_DBG(VPORT_LID_VP_FMT "LID not assigned: the VPortGUID is the "
			"GUID of a physical port\n",
			VPORT_LID_VP_ARGS(nodep, physPortp, vport));
		return VSTATUS_BAD;
	}

	/*
	 * Persistence: keep the LID already bound to this PortGUID, or the LID
	 * the HCA reports if we have no binding yet.  Only allocate a fresh LID
	 * when neither is usable (first time seen, or the old LID was taken).
	 */
	lid = sm_vport_expected_lid(vport);
	rc = -1;

	/*
	 * SR-IOV LID block: VPort n of a PF that owns a block always uses
	 * base + n.  The slot is reserved for this PF, so it is only ever held by
	 * one of its own VPorts; one that is gone is released here so the slot can
	 * be reused when VFs are re-created with new GUIDs.
	 */
	{
		STL_LID slot = sm_vport_block_slot(physPortp->portData,
			vport->vportIndex);

		if (slot != STL_LID_RESERVED && slot != lid) {
			sm_vport_free_absent_slot(slot, guid);
			rc = sm_vport_set_lid(slot, guid, physPortp->portData->guid);
			if (rc >= 0) {
				if (sm_config.sm_debug_lid_assign)
					IB_LOG_INFINI_INFO_FMT(__func__,
						"vport " FMT_U64 " index %u uses SR-IOV block slot lid 0x%x"
						" (was 0x%x)", guid, vport->vportIndex, slot, lid);
				lid = slot;
			}
		}
	}

	if (rc < 0)
		rc = sm_vport_set_lid(lid, guid, physPortp->portData->guid);
	if (rc < 0) {
		/*
		 * A LID of 0 just means this VPort was never seen before and the HCA
		 * holds none.  Anything else is a LID that is out of range or owned by
		 * another GUID, which is worth reporting.
		 */
		if (lid != STL_LID_RESERVED) {
			VPORT_LID_DBG(VPORT_LID_VP_FMT "expected LID 0x%x cannot be used (%s); "
				"allocating a new LID\n",
				VPORT_LID_VP_ARGS(nodep, physPortp, vport), (unsigned int)lid,
				(lid < STL_LID_UNICAST_BEGIN || lid > STL_GET_UNICAST_LID_MAX()) ?
					"outside the unicast LID range" :
				(lidmap[lid].guid != 0 && lidmap[lid].guid != guid) ?
					"already assigned to another GUID" :
					"it could not be bound to this GUID");
		}
		/*
		 * A fresh LID: prefer one inside the aligned block the HFI's single
		 * ternary DLID/SLID check already has to admit, so the check stays
		 * tight.  Fall back to any free LID when there is no room there.
		 */
		lid = sm_vport_find_aligned_lid(physPortp->portData);
		if (lid == STL_LID_RESERVED) {
			lid = sm_find_next_lid(0);
			if (sm_config.sm_debug_lid_assign)
				IB_LOG_INFINI_INFO_FMT(__func__,
					"no free LID in the aligned block of port LID 0x%x for vport "
					FMT_U64 "; using general allocation (HFI LID check may widen)",
					physPortp->portData->lid, guid);
		}
		if (lid == STL_LID_RESERVED) {
			VPORT_LID_DBG(VPORT_LID_VP_FMT "LID not assigned: no free unicast "
				"LID is available\n",
				VPORT_LID_VP_ARGS(nodep, physPortp, vport));
			return VSTATUS_BAD;
		}
		rc = sm_vport_set_lid(lid, guid, physPortp->portData->guid);
		if (rc < 0) {
			VPORT_LID_DBG(VPORT_LID_VP_FMT "LID not assigned: the new LID 0x%x "
				"could not be bound to the VPortGUID\n",
				VPORT_LID_VP_ARGS(nodep, physPortp, vport), (unsigned int)lid);
			return VSTATUS_BAD;
		}
	}

	/*
	 * VPort_t is rebuilt every sweep, so vport->lid carries no history here.
	 * vportInfo.LID is what the HCA currently holds (read during discovery);
	 * push VPortInfo only when it differs from the persistent LID.
	 */
	if (vport->vportInfo.LID != lid)
		vport->dirty = 1;
	vport->lid = lid;
	vport->lmc = 0;

	if (newLidCount)
		*newLidCount = rc;

	return VSTATUS_OK;
}

/*
 * IBTA Volume 1, Release 1.4, Annex A18.2.4 "Allowed SLs": VHCA consumers
 * are subject to a fabric-wide policy governing SL usage, which the SM
 * enforces by programming each VPort's VPortInfo.SLMask (CA18-4: any SL
 * not set in a VPort's SLMask is silently dropped for that VPort's traffic).
 * The spec does not prescribe how the FM computes this policy value, so we
 * derive it the same way physical ports' SL usage is already known to the
 * SM: for every Virtual Fabric this VPort is a member of (matched via its
 * VPortPartitionTable, vport->pPKey[] -- refreshed by
 * sm_set_vport_pkey(), which MUST run before this helper each sweep -- against
 * VirtualFabrics->v_fabric_all[].pkey, the same PKEY_VALUE() comparison idiom
 * used throughout sm_partMgr.c), OR in that VF's QosConfig base_sl, resp_sl
 * and mcast_sl bits (skipping resp_sl/mcast_sl when unspecified or equal to
 * base_sl, mirroring sm_qos.c's existing SL-bitmask-building pattern).
 * Standby VFs are excluded, matching how they are excluded fabric-wide from
 * live QoS programming elsewhere in the SM.  Returns the VPort's current
 * cached SLMask unchanged if the Partition Table isn't valid yet (pkey Set
 * not yet current for this sweep) -- the caller will retry on a later sweep
 * once sm_set_vport_pkey() has populated vport->pPKey.
 */
static uint16_t
_compute_vport_slmask(Topology_t *topop, VPort_t *vport)
{
	VirtualFabrics_t *vfs;
	uint16_t slMask;
	uint16_t pkeyCap;
	uint32_t i, vf;

	if (!vport->pkeyValid || !(vfs = topop->vfs_ptr))
		return vport->vportInfo.SLMask;

	slMask = 0;
	pkeyCap = vport->vnodeInfo.PartitionCap;
	if (pkeyCap > SM_PKEYS)
		pkeyCap = SM_PKEYS;

	for (i = 0; i < pkeyCap; ++i) {
		uint16_t pkeyVal;

		if (!vport->pPKey[i].AsReg16)
			continue;
		pkeyVal = PKEY_VALUE(vport->pPKey[i].AsReg16);

		for (vf = 0; vf < vfs->number_of_vfs_all; ++vf) {
			VF_t *vfp = &vfs->v_fabric_all[vf];
			QosConfig_t *qosp;

			if (vfp->standby)
				continue;
			if (PKEY_VALUE(vfp->pkey) != pkeyVal)
				continue;

			qosp = &vfs->qos_all[vfp->qos_index];
			slMask |= (uint16_t)(1u << qosp->base_sl);
			if (qosp->resp_sl_specified && qosp->resp_sl != qosp->base_sl)
				slMask |= (uint16_t)(1u << qosp->resp_sl);
			if (qosp->mcast_sl_specified && qosp->mcast_sl != qosp->base_sl)
				slMask |= (uint16_t)(1u << qosp->mcast_sl);
		}
	}

	return slMask;
}

/*
 * Push (and, if necessary, refresh) a VPort's LID and SLMask via a single
 * VPortInfo Set.  These two fields are combined into one MAD here (rather
 * than each owning a separate SM_Set_VPortInfo() call) because they are
 * both plain fields of the same STL_VPORT_INFO attribute; issuing two Sets
 * of the same attribute back-to-back every sweep would be redundant.
 * NOTE: sm_set_vport_pkey() (VPortPartitionTable is a *separate* attribute/
 * MAD) must be called before this function each sweep, since the SLMask
 * computed here depends on vport->pPKey being current.
 */
Status_t
sm_initialize_vport(ParallelSweepContext_t *psc, SmMaiHandle_t *fd,
	Topology_t *topop, Node_t *nodep, Port_t *physPortp, VPort_t *vport)
{
	STL_VPORT_INFO vpi;
	SmpAddr_t addr;
	uint32_t amod;
	uint32_t madStatus = 0;
	uint16_t newSlMask;
	uint8_t cachedPortState;
	boolean slMaskChanged;
	Status_t status;

	if (!physPortp || !physPortp->portData || !vport)
		return VSTATUS_ILLPARM;
	if (!vport->guidValid) {
		VPORT_LID_DBG(VPORT_LID_VP_FMT "VPortInfo (LID) not pushed: the VPort "
			"was not successfully discovered (no valid NodeGUID/PortGUID)\n",
			VPORT_LID_VP_ARGS(nodep, physPortp, vport));
		return VSTATUS_OK;
	}

	newSlMask = _compute_vport_slmask(topop, vport);
	slMaskChanged = (newSlMask != vport->vportInfo.SLMask);

	if (!vport->dirty && !slMaskChanged && !sm_config.forceAttributeRewrite)
		return VSTATUS_OK;

	/*
	 * A VPort that needs its own LID but has none (assignment failed earlier
	 * this sweep, see the "VPort LID:" lines) must not be left unnoticed: the
	 * Set below would still go out, carrying LID 0, when only the SLMask
	 * changed.
	 */
	if (vport->lid == STL_LID_RESERVED)
		VPORT_LID_DBG(VPORT_LID_VP_FMT "no LID is assigned (LID 0); the VPortInfo "
			"Set still goes out and carries LID 0 (%s)\n",
			VPORT_LID_VP_ARGS(nodep, physPortp, vport),
			vport->lidRequired ? "LIDRequired is set" : "LIDRequired is clear");

	amod = ((uint32_t)vport->vportIndex << 16);
	vpi = vport->vportInfo;
	/* Remember the cached state: the Set below overwrites PortState with the
	 * NoStateChange sentinel, which must never end up in the cache. */
	cachedPortState = vpi.u1.s.PortState;
	vpi.LID = vport->lid;
	vpi.SLMask = newSlMask;
	/*
	 * IBTA Annex A18.4.2.3 Table 636: CPortState value 0 ("NoStateChange")
	 * is a Set-only sentinel meaning "leave PortState alone".  This Set is
	 * only pushing LID/SLMask/config, not a deliberate state transition,
	 * so PortState must NOT carry a live state value here -- doing so would
	 * either re-send a stale cached state or (as this line previously did)
	 * unconditionally force the VPort straight to Active with no staging.
	 * Actual Init->Active transitions are driven by sm_activate_all_vports()
	 * (sm_activate.c), which runs after the physical port has reached
	 * Active for this sweep and mirrors that state onto eligible VPorts.
	 */
	vpi.u1.s.PortState = 0;

	SMP_ADDR_SET_DR(&addr, physPortp->path);
	psc_unlock(psc);
	status = SM_Set_VPortInfo(fd, amod, &addr, &vpi, sm_config.mkey, &madStatus);
	psc_lock(psc);

	if (status == VSTATUS_OK) {
		/*
		 * vpi now holds the Set response.  A device that reports its live
		 * PortState is believed, but PortState 0 is the Set-only
		 * NoStateChange sentinel and not a port state: it means the request
		 * was echoed back, so keep the state that was cached before the Set
		 * until the next discovery refresh or activation reads the real one.
		 */
		if (vpi.u1.s.PortState == 0)
			vpi.u1.s.PortState = cachedPortState;
		if (vpi.LID != vport->lid)
			VPORT_LID_DBG(VPORT_LID_VP_FMT "the Set was accepted but the device "
				"reports LID 0x%x instead of the requested LID 0x%x; the LID was "
				"not applied and the Set will be retried next sweep\n",
				VPORT_LID_VP_ARGS(nodep, physPortp, vport),
				(unsigned int)vpi.LID, (unsigned int)vport->lid);
		vport->vportInfo = vpi;
		vport->dirty = 0;
	} else {
		VPORT_LID_DBG(VPORT_LID_VP_FMT "VPortInfo Set of LID 0x%x failed: "
			"status %d%s, MAD status 0x%x\n",
			VPORT_LID_VP_ARGS(nodep, physPortp, vport), (unsigned int)vport->lid,
			(int)status, status == VSTATUS_TIMEOUT ? " (timeout)" : "",
			(unsigned int)madStatus);
	}
	return status;
}

/*
 * Push (and, if necessary, refresh) a VPort's IBTA Annex A18.4.2.8
 * VPortPartitionTable, computed by sm_compute_vport_pkeys() from the parent
 * physical port's table and the VPort's own vFabric membership.
 *
 * The Set is issued at least once per VPort instance (pkeyProgrammed clear),
 * even when the discovery Get already matches: JKR/CYR firmware answers the
 * Get with the parent's block-0 mirror until a Set is stored, and only the
 * Set is forwarded to the host VF driver.
 */
Status_t
sm_set_vport_pkey(ParallelSweepContext_t *psc, SmMaiHandle_t *fd,
	Node_t *nodep, Port_t *physPortp, VPort_t *vport)
{
	SmpAddr_t addr;
	uint16_t pkeyCap;
	uint16_t pkeyBlkCnt;
	uint16_t blkNum;
	size_t pkeyBytes;
	int dropped;
	STL_PKEY_ELEMENT table[SM_PKEYS];
	Status_t status = VSTATUS_OK;

	if (!physPortp || !physPortp->portData || !vport)
		return VSTATUS_ILLPARM;
	if (!vport->guidValid)
		return VSTATUS_OK;

	pkeyCap = vport->vnodeInfo.PartitionCap;
	if (pkeyCap == 0)
		return VSTATUS_OK;

	pkeyBlkCnt = (pkeyCap + NUM_PKEY_ELEMENTS_BLOCK - 1) / NUM_PKEY_ELEMENTS_BLOCK;
	if (pkeyBlkCnt > (SM_PKEYS / NUM_PKEY_ELEMENTS_BLOCK))
		pkeyBlkCnt = SM_PKEYS / NUM_PKEY_ELEMENTS_BLOCK;
	pkeyBytes = (size_t)pkeyBlkCnt * NUM_PKEY_ELEMENTS_BLOCK * sizeof(STL_PKEY_ELEMENT);

	if (!physPortp->portData->current.pkeys) {
		/* Physical Partition Table not yet current; retry on a later sweep. */
		return VSTATUS_OK;
	}

	dropped = sm_compute_vport_pkeys(physPortp, vport, sm_topop->vfs_ptr, table,
		(uint16_t)(pkeyBlkCnt * NUM_PKEY_ELEMENTS_BLOCK));

	if (vport->pkeyProgrammed && vport->pkeyValid &&
		!memcmp(vport->pPKey, table, pkeyBytes) &&
		!sm_config.forceAttributeRewrite) {
		return VSTATUS_OK;
	}

	if (dropped) {
		IB_LOG_WARN_FMT(__func__,
			"Node %s ["FMT_U64":%d"FMT_PN"] VPort %u GUID "FMT_U64": %d P_Key%s "
			"left out of the VPort Partition Table (PartitionCap %u or parent "
			"table full); Virtual Fabric memberships may be affected!",
			sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID, physPortp->index,
			sm_GetLogPortName(physPortp), vport->vportIndex, vport->vnodeInfo.PortGUID,
			dropped, dropped > 1 ? "s" : "", vport->vnodeInfo.PartitionCap);
	}

	SMP_ADDR_SET_DR(&addr, physPortp->path);

	for (blkNum = 0; blkNum < pkeyBlkCnt; ++blkNum) {
		uint32_t amod = ((uint32_t)vport->vportIndex << 16) | blkNum;
		uint32_t madStatus = 0;
		STL_VPORT_PARTITION_TABLE blk;

		/* The Set copies the device's response back into its buffer. */
		memcpy(&blk, &table[blkNum * NUM_PKEY_ELEMENTS_BLOCK], sizeof(blk));
		psc_unlock(psc);
		status = SM_Set_VPortPartitionTable(fd, amod, &addr, &blk,
			sm_config.mkey, &madStatus);
		psc_lock(psc);

		if (status != VSTATUS_OK) {
			IB_LOG_WARN_FMT(__func__,
				"Failed to set VPort Partition Table for node %s guid "FMT_U64
				" VPort index %u block %u",
				sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID,
				vport->vportIndex, blkNum);
			/* Not programmed by this SM; Set again next sweep. */
			vport->pkeyProgrammed = 0;
			return status;
		}
	}

	memcpy(vport->pPKey, table, pkeyBytes);
	vport->pkeyValid = 1;
	vport->pkeyProgrammed = 1;

	return VSTATUS_OK;
}

/*
 * Compute the HFI DLID/SLID check (value, mask) that admits the physical
 * port's LID/LMC range and every VPort LID.
 *
 * HFI polarity: a 1 bit in the mask means the bit is COMPARED (VC HAS A.6.7
 * FPE_CFG_PORT_DLID.dlid_mask, JKR HAS 14.13.4.15 SendCtxtCheckSLID.Mask), so
 * the mask starts as the LMC range and loses every bit in which a VPort LID
 * differs from the physical LID.  This is the same reduction the HFI firmware
 * performed itself before the FM was made responsible for VPort LID
 * reachability (STL-79726).
 *
 * TRADEOFF: the HFI has a single (value, mask) ternary entry for the DLID
 * check and one for the SLID check.  The result is a superset filter, not an
 * aligned block: the mask clears every bit in which any VPort LID differs from
 * the physical LID, so it admits every LID matching the physical LID in the
 * remaining bits.  The cleared bits need not be contiguous, so the admitted
 * LIDs need not be contiguous either, and they include LIDs assigned to other
 * ports.  The more the VPort LIDs differ from the physical LID the weaker the
 * HFI's own SLID anti-spoofing and DLID filtering become.  For example physLid
 * 0x10 with VPort LIDs 0x11..0x20 yields mask 0xffffc0, which admits
 * 0x00..0x3f although only 0x10..0x20 are assigned; physLid 0x10 with a single
 * VPort LID 0x110 yields mask 0xfffeff, which admits 0x10 and 0x110 only.
 * The check is tight when the VPort LIDs lie in a small aligned block around
 * the physical LID's LMC range.  For ports in SrIovDeviceGroup the SM reserves
 * such a block (PF LID at the base, VPort n at base + n), so the check admits
 * exactly that block.  For other ports sm_vport_assign_lid() places a NEW VPort
 * LID near the physical LID when a free LID exists (sm_vport_find_aligned_lid);
 * LIDs already bound to a PortGUID or adopted from the HCA are not moved, and a
 * port whose neighboring LIDs are all taken falls back to the general
 * allocator.  Switch forwarding is not affected, because switches forward only
 * LIDs that have LFT entries.  sm_set_vport_lid_check() logs a warning when the
 * filter admits more LIDs than the smallest power-of-two block that could hold
 * the assigned LIDs.
 *
 * Returns FALSE when there is no usable physical LID to anchor the check.
 */
static boolean
_vport_compute_lid_check(const PortData_t *pd, uint32_t *valuep, uint32_t *maskp)
{
	uint32_t physLid = pd->lid;
	uint32_t mask;
	uint32_t v;

	if (physLid == STL_LID_RESERVED || physLid == STL_LID_PERMISSIVE ||
		physLid > STL_GET_UNICAST_LID_MAX())
		return FALSE;

	mask = ~((1U << pd->lmc) - 1) & 0xFFFFFF;

	for (v = 0; v < pd->numVPorts; ++v) {
		const VPort_t *vp = &pd->vports[v];

		/* VPort0 is the physical port; the others need a usable unicast LID. */
		if (vp->vportIndex == 0 || !vp->guidValid)
			continue;
		if (vp->lid == STL_LID_RESERVED || vp->lid == STL_LID_PERMISSIVE ||
			vp->lid > STL_GET_UNICAST_LID_MAX())
			continue;
		mask &= ~(vp->lid ^ physLid);
	}

	*maskp = mask & 0xFFFFFF;
	*valuep = physLid & *maskp;
	return TRUE;
}

/*
 * Count the LIDs the (value, mask) block admits and the LIDs actually assigned
 * to this port (its physical LID/LMC range plus the distinct VPort LIDs outside
 * that range).  Only called when the check is (re)programmed, so the quadratic
 * duplicate scan over the VPorts is cheap.
 */
static void
_vport_lid_check_counts(const PortData_t *pd, uint32_t mask,
	uint64_t *admittedp, uint32_t *assignedp)
{
	uint64_t admitted = 1;
	uint32_t assigned = 1U << pd->lmc;
	uint32_t physLo = pd->lid & ~((1U << pd->lmc) - 1);
	uint32_t physHi = physLo + (1U << pd->lmc) - 1;
	uint32_t b, v, w;

	for (b = 0; b < 24; ++b) {
		if (!(mask & (1U << b)))
			admitted <<= 1;
	}

	for (v = 0; v < pd->numVPorts; ++v) {
		const VPort_t *vp = &pd->vports[v];
		boolean seen = FALSE;

		if (vp->vportIndex == 0 || !vp->guidValid)
			continue;
		if (vp->lid == STL_LID_RESERVED || vp->lid == STL_LID_PERMISSIVE ||
			vp->lid > STL_GET_UNICAST_LID_MAX())
			continue;
		if (vp->lid >= physLo && vp->lid <= physHi)
			continue;
		for (w = 0; w < v && !seen; ++w) {
			const VPort_t *op = &pd->vports[w];
			if (op->vportIndex != 0 && op->guidValid && op->lid == vp->lid)
				seen = TRUE;
		}
		if (!seen)
			++assigned;
	}

	*admittedp = admitted;
	*assignedp = assigned;
}

/*
 * A failed Get(PortInfoExtension) is non-fatal (a device without the attribute
 * is legal), so the same failure would otherwise be logged on every sweep for
 * as long as the port stays up.  The last logged failure status is kept per
 * port in the persistent port structure: a failure is logged only when its
 * status differs from the one already logged, and a later successful Get logs
 * one recovery message.
 */
static boolean
_pie_get_failure_is_new(const Port_t *portp, Status_t status)
{
	PopoPort_t *poportp = portp->poportp;

	if (!poportp)
		return TRUE;
	if (poportp->pie.lastGetFailStatus == (uint32_t)status)
		return FALSE;
	poportp->pie.lastGetFailStatus = (uint32_t)status;
	return TRUE;
}

static boolean
_pie_get_recovered(const Port_t *portp)
{
	PopoPort_t *poportp = portp->poportp;

	if (!poportp || poportp->pie.lastGetFailStatus == 0)
		return FALSE;
	poportp->pie.lastGetFailStatus = 0;
	return TRUE;
}

/*
 * Program PortInfoExtension.VirtualLIDSubfields.DLIDCheck and SLIDCheck on an
 * HFI port that has virtualization enabled, so the HFI receive DLID check and
 * the send-context SLID check admit the independently assigned VPort LIDs.
 * The HFI firmware applies these values as written and no longer widens them
 * itself; the driver only programs the physical LID range.
 *
 * Must run after the physical PortInfo Set: a LID/LMC change resets both
 * checks to the physical range.  The extension is read back each sweep and
 * only Set when it differs from the computed value.  Enable and DLIDTop are
 * left as the device reports them (SLIDCheck.NeighborDevice likewise).
 *
 * A device that does not implement PortInfoExtension is not an error: VPort
 * LIDs then simply keep whatever reachability the device itself provides.
 */
Status_t
sm_set_vport_lid_check(ParallelSweepContext_t *psc, SmMaiHandle_t *fd,
	Node_t *nodep, Port_t *physPortp)
{
	PortData_t *pd;
	STL_PORT_INFO_EXTENSION pie;
	SmpAddr_t addr;
	uint32_t amod;
	uint32_t madStatus = 0;
	uint32_t value;
	uint32_t mask;
	Status_t status;

	if (!physPortp || !physPortp->portData)
		return VSTATUS_ILLPARM;

	pd = physPortp->portData;
	/*
	 * The cached extension is only exported by SA while this sweep's Get/Set
	 * succeeds, so start each pass invalid and set the flag on success only.
	 */
	pd->portInfoExtensionValid = 0;
	if (!pd->virtualizationEnabled || !pd->vports || physPortp->index == 0)
		return VSTATUS_OK;
	if (!_vport_compute_lid_check(pd, &value, &mask))
		return VSTATUS_OK;

	amod = (1 << 24) | physPortp->index;
	SMP_ADDR_SET_DR(&addr, physPortp->path);

	memset(&pie, 0, sizeof(pie));
	psc_unlock(psc);
	status = SM_Get_PortInfoExtension(fd, amod, &addr, &pie);
	psc_lock(psc);
	if (status != VSTATUS_OK) {
		/*
		 * Not fatal to the sweep (a device without PortInfoExtension keeps
		 * whatever reachability it provides), but the cache is now unknown, so
		 * it stays invalid and SA does not export VirtualLIDSubfields for it.
		 */
		if (_pie_get_failure_is_new(physPortp, status))
			IB_LOG_WARN_FMT(__func__,
				"Get(PortInfoExtension) failed (%d) for node %s guid "FMT_U64
				" port %d"FMT_PN"; VPort LID checks not programmed and "
				"VirtualLIDSubfields not reported by SA (repeats of the same "
				"failure are not logged)",
				status, sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID,
				physPortp->index, sm_GetLogPortName(physPortp));
		return VSTATUS_OK;
	}
	if (_pie_get_recovered(physPortp))
		IB_LOG_INFINI_INFO_FMT(__func__,
			"Get(PortInfoExtension) succeeded again for node %s guid "FMT_U64
			" port %d"FMT_PN,
			sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID,
			physPortp->index, sm_GetLogPortName(physPortp));

	if (pie.VirtualLIDSubfields.DLIDCheck.s.target_dlid == value &&
		pie.VirtualLIDSubfields.DLIDCheck.s.Mask == mask &&
		pie.VirtualLIDSubfields.SLIDCheck.s.SLIDFilter == value &&
		pie.VirtualLIDSubfields.SLIDCheck.s.Mask == mask) {
		pd->portInfoExtension = pie;
		pd->portInfoExtensionValid = 1;
		return VSTATUS_OK;
	}

	pie.VirtualLIDSubfields.DLIDCheck.s.target_dlid = value;
	pie.VirtualLIDSubfields.DLIDCheck.s.Mask = mask;
	pie.VirtualLIDSubfields.SLIDCheck.s.SLIDFilter = value;
	pie.VirtualLIDSubfields.SLIDCheck.s.Mask = mask;

	psc_unlock(psc);
	status = SM_Set_PortInfoExtension(fd, amod, &addr, &pie,
		(pd->portInfo.M_Key == 0) ? sm_config.mkey : pd->portInfo.M_Key, &madStatus);
	psc_lock(psc);
	if (status != VSTATUS_OK) {
		IB_LOG_WARN_FMT(__func__,
			"Failed to set VPort LID checks (value 0x%x mask 0x%x) for node %s guid "FMT_U64
			" port %d"FMT_PN": status %d madStatus 0x%x",
			value, mask, sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID,
			physPortp->index, sm_GetLogPortName(physPortp), status, madStatus);
		return status;
	}

	pd->portInfoExtension = pie;
	pd->portInfoExtensionValid = 1;

	/*
	 * The single ternary (value, mask) entry is a superset filter, so some
	 * admitted-but-unassigned LIDs are unavoidable.  Warn only when it admits
	 * more LIDs than the smallest power-of-two block that could hold the
	 * assigned LIDs, i.e. when some VPort LIDs differ from the physical LID in
	 * high bits (allocated before aligned placement, adopted from the HCA, no
	 * free LID nearby, or the port is not in SrIovDeviceGroup).  Logged (with
	 * SmDebug) only when the check is programmed, not on every sweep.
	 */
	{
		uint64_t admitted;
		uint64_t minBlock = 1;
		uint32_t assigned;

		_vport_lid_check_counts(pd, mask, &admitted, &assigned);
		while (minBlock < assigned)
			minBlock <<= 1;

		if (sm_config.debug && admitted > minBlock)
			IB_LOG_WARN_FMT(__func__,
				"VPort LID check for node %s guid "FMT_U64" port %d"FMT_PN
				" (LID 0x%x value 0x%x mask 0x%x) admits %u LIDs for %u assigned "
				"LIDs; the smallest possible block is %u.  Some VPort LIDs differ "
				"from the physical LID in high bits (allocated earlier, adopted "
				"from the HCA, no free LID nearby, or port not in "
				"SrIovDeviceGroup), which weakens the HFI SLID/DLID checks",
				sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID,
				physPortp->index, sm_GetLogPortName(physPortp),
				pd->lid, value, mask, (unsigned int)admitted, assigned,
				(unsigned int)minBlock);
	}

	if (sm_config.debug)
		IB_LOG_INFINI_INFO_FMT(__func__,
			"VPort LID checks set to value 0x%x mask 0x%x for node %s guid "FMT_U64
			" port %d"FMT_PN, value, mask, sm_nodeDescString(nodep),
			nodep->nodeInfo.NodeGUID, physPortp->index, sm_GetLogPortName(physPortp));
	return VSTATUS_OK;
}

/*
 * Compute the SLID check an ingress switch port needs so it admits packets
 * from the neighbor HFI's physical LID/LMC range and from every VPort LID.
 *
 * Switch polarity (MYR TM_SLID_CHK_CTRL: SLID_LMC "disable check on SLID
 * bits", firmware Mask = (1 << lmc) - 1): a 1 bit in the mask means the bit is
 * IGNORED, the opposite of the HFI's compare polarity, so the ignore mask is
 * the complement of the HFI compare mask.  The filter stays the HFI's physical
 * LID so the LID the switch reports in PortInfo still matches what the FM
 * expects for that port.
 */
static boolean
_vport_switch_slid_expected(const PortData_t *hfiPd, uint32_t *filterp,
	uint32_t *ignorep)
{
	uint32_t value;
	uint32_t compareMask;

	if (!_vport_compute_lid_check(hfiPd, &value, &compareMask))
		return FALSE;

	*ignorep = ~compareMask & 0xFFFFFF;
	*filterp = hfiPd->lid & 0xFFFFFF;
	return TRUE;
}

/*
 * The MYR switch derives the LMC it reports in PortInfo from its SLID mask:
 * the number of contiguous low-order 1 bits.  Reproduce that so the FM can
 * tell a widened VPort mask from a real LMC change.
 */
static uint32_t
_switch_slid_readback_lmc(uint32_t ignoreMask)
{
	uint32_t i;

	for (i = 0; i < 16; ++i) {
		if (!(ignoreMask & (1U << i)))
			break;
	}
	return i & 0xF;
}

/*
 * Program PortInfoExtension.VirtualLIDSubfields.SLIDCheck on the ingress
 * switch port facing a virtualization-enabled HFI port, so the switch admits
 * packets whose SLID is one of the independently assigned VPort LIDs.
 *
 * The switch is programmed from the neighbor HFI's physical LID/LMC only
 * (sm_initialize_port(), SmaSpoofingCheck), so every VPort-sourced packet
 * would otherwise be counted as a receive-constraint (BadSLIDRange) error and
 * dropped at the switch.
 *
 * Runs after the VPort LIDs are assigned and after the switch port's PortInfo
 * Set: a PortInfo Set that changes LID or LMC makes the switch firmware reset
 * the check to the physical range.  The extension is read back each sweep and
 * only Set when it differs from the computed value.  Enable, DLIDCheck,
 * DLIDTop, TelemSrcSel and PortSubdivision are returned exactly as the switch
 * reported them (the firmware rewrites them from a Set), so only SLIDFilter,
 * Mask and NeighborDevice change.
 *
 * Skipped when SmaSpoofingCheck is off (the port is permissive).  A switch
 * that does not implement PortInfoExtension (failed Get) is not an error: VPort
 * traffic then keeps whatever the switch allows, and the condition is logged.
 * A failed Set is returned to the caller: the switch may still drop
 * VPort-sourced packets, so the sweep must not report the VPort LIDs as
 * programmed.  The cached extension is left unchanged, so the next sweep reads
 * the switch back and retries.
 */
Status_t
sm_set_switch_vport_slid_check(ParallelSweepContext_t *psc, SmMaiHandle_t *fd,
	Topology_t *topop, Port_t *hfiPortp)
{
	PortData_t *hfiPd;
	PortData_t *swPd;
	Port_t *swPortp;
	Node_t *swNodep;
	STL_PORT_INFO_EXTENSION pie;
	SmpAddr_t addr;
	uint32_t amod;
	uint32_t madStatus = 0;
	uint32_t filter;
	uint32_t ignore;
	Status_t status;

	if (!sm_config.sma_spoofing_check)
		return VSTATUS_OK;
	if (!hfiPortp || !hfiPortp->portData)
		return VSTATUS_ILLPARM;

	hfiPd = hfiPortp->portData;
	if (!hfiPd->virtualizationEnabled || !hfiPd->vports || hfiPortp->index == 0)
		return VSTATUS_OK;
	if (!_vport_switch_slid_expected(hfiPd, &filter, &ignore))
		return VSTATUS_OK;

	/* The other side of the cable must be an active external switch port. */
	swPortp = sm_find_port(topop, hfiPortp->nodeno, hfiPortp->portno);
	if (!sm_valid_port(swPortp) || swPortp->state <= IB_PORT_DOWN ||
		swPortp->index == 0 || !swPortp->portData)
		return VSTATUS_OK;
	swNodep = sm_find_port_node(topop, swPortp);
	if (!swNodep || swNodep->nodeInfo.NodeType != NI_TYPE_SWITCH)
		return VSTATUS_OK;
	if (!sm_stl_port(swPortp))
		return VSTATUS_OK;

	swPd = swPortp->portData;
	if (!sm_is_portinfoext_needed(swPortp->index, &swPd->portInfo,
			&swNodep->switchInfo, SM_PIE_CHECK_PSD) &&
		!StlPortHasVirtualLIDSubfields(&swPd->portInfo))
		return VSTATUS_OK;

	amod = (1 << 24) | swPortp->index;
	SMP_ADDR_SET_DR(&addr, PathToPort(swNodep, swPortp));

	memset(&pie, 0, sizeof(pie));
	psc_unlock(psc);
	status = SM_Get_PortInfoExtension(fd, amod, &addr, &pie);
	psc_lock(psc);
	if (status != VSTATUS_OK) {
		if (_pie_get_failure_is_new(swPortp, status))
			IB_LOG_WARN_FMT(__func__,
				"Get(PortInfoExtension) failed (%d) for switch %s guid "FMT_U64
				" port %d"FMT_PN"; VPort SLID check not programmed (repeats "
				"of the same failure are not logged)",
				status, sm_nodeDescString(swNodep), swNodep->nodeInfo.NodeGUID,
				swPortp->index, sm_GetLogPortName(swPortp));
		return VSTATUS_OK;
	}
	if (_pie_get_recovered(swPortp))
		IB_LOG_INFINI_INFO_FMT(__func__,
			"Get(PortInfoExtension) succeeded again for switch %s guid "FMT_U64
			" port %d"FMT_PN,
			sm_nodeDescString(swNodep), swNodep->nodeInfo.NodeGUID,
			swPortp->index, sm_GetLogPortName(swPortp));

	if (pie.VirtualLIDSubfields.SLIDCheck.s.SLIDFilter == filter &&
		pie.VirtualLIDSubfields.SLIDCheck.s.Mask == ignore &&
		pie.VirtualLIDSubfields.SLIDCheck.s.NeighborDevice == 1) {
		swPd->portInfoExtension = pie;
		return VSTATUS_OK;
	}

	pie.VirtualLIDSubfields.SLIDCheck.s.SLIDFilter = filter;
	pie.VirtualLIDSubfields.SLIDCheck.s.Mask = ignore;
	pie.VirtualLIDSubfields.SLIDCheck.s.NeighborDevice = 1;

	psc_unlock(psc);
	status = SM_Set_PortInfoExtension(fd, amod, &addr, &pie,
		(swPd->portInfo.M_Key == 0) ? sm_config.mkey : swPd->portInfo.M_Key,
		&madStatus);
	psc_lock(psc);
	if (status != VSTATUS_OK) {
		IB_LOG_WARN_FMT(__func__,
			"Failed to set VPort SLID check (filter 0x%x ignore mask 0x%x) for switch %s guid "
			FMT_U64" port %d"FMT_PN": status %d madStatus 0x%x",
			filter, ignore, sm_nodeDescString(swNodep), swNodep->nodeInfo.NodeGUID,
			swPortp->index, sm_GetLogPortName(swPortp), status, madStatus);
		return status;
	}

	swPd->portInfoExtension = pie;
	if (sm_config.debug)
		IB_LOG_INFINI_INFO_FMT(__func__,
			"VPort SLID check set to filter 0x%x ignore mask 0x%x for switch %s guid "
			FMT_U64" port %d"FMT_PN, filter, ignore, sm_nodeDescString(swNodep),
			swNodep->nodeInfo.NodeGUID, swPortp->index, sm_GetLogPortName(swPortp));
	return VSTATUS_OK;
}

Status_t
sm_lidmap_alloc(void)
{
	Status_t s;

	DEBUG_ASSERT(!lidmap);
	DEBUG_ASSERT(!sm_GuidToLidMap);
	DEBUG_ASSERT(!missingDevHead && !missingDevTail);

	lidmap = NULL;
	s = vs_pool_alloc(&sm_pool, sizeof(LidMap_t) * (STL_GET_UNICAST_LID_MAX() + 1), (void*)&lidmap);
	if (s != VSTATUS_OK || !lidmap) {
		s = VSTATUS_NOMEM;
		return s;
	}
	memset(lidmap, 0, sizeof(LidMap_t) * (STL_GET_UNICAST_LID_MAX() + 1));

	s = vs_pool_alloc(&sm_pool, sizeof(cl_qmap_t), (void *)&sm_GuidToLidMap);
	if (s != VSTATUS_OK || !sm_GuidToLidMap) {
		IB_LOG_ERROR0("can't malloc GuidToLidMap");
		s = VSTATUS_NOMEM;
		return s;
	}
	cl_qmap_init(sm_GuidToLidMap, NULL);

	sm_lid_resv = NULL;
	s = vs_pool_alloc(&sm_pool, SM_LID_RESV_BYTES(), (void *)&sm_lid_resv);
	if (s != VSTATUS_OK || !sm_lid_resv) {
		IB_LOG_ERROR0("can't malloc SR-IOV LID reservation map");
		sm_lid_resv = NULL;
		return VSTATUS_NOMEM;
	}
	memset(sm_lid_resv, 0, SM_LID_RESV_BYTES());

	sm_lid_claimed = NULL;
	sm_lid_claimed_topop = NULL;
	s = vs_pool_alloc(&sm_pool, SM_LID_RESV_BYTES(), (void *)&sm_lid_claimed);
	if (s != VSTATUS_OK || !sm_lid_claimed) {
		IB_LOG_ERROR0("can't malloc SR-IOV claimed LID map");
		sm_lid_claimed = NULL;
		return VSTATUS_NOMEM;
	}

	missingDevHead = missingDevTail = NULL;

	return s;
}

void
sm_lidmap_free(void)
{
	if (lidmap) {
		vs_pool_free(&sm_pool, lidmap);
		lidmap = NULL;
	}

	if (sm_GuidToLidMap) {
		cl_qmap_remove_all(sm_GuidToLidMap);
		vs_pool_free(&sm_pool, sm_GuidToLidMap);
		sm_GuidToLidMap = NULL;
	}

	if (sm_lid_resv) {
		vs_pool_free(&sm_pool, sm_lid_resv);
		sm_lid_resv = NULL;
	}

	if (sm_lid_claimed) {
		vs_pool_free(&sm_pool, sm_lid_claimed);
		sm_lid_claimed = NULL;
	}
	sm_lid_claimed_topop = NULL;

	while (missingDevHead) {
		MissingLidEntry_t *m = missingDevHead->next;
		vs_pool_free(&sm_pool, missingDevHead);
		missingDevHead = m;
	}
	missingDevHead = missingDevTail = NULL;
}

Status_t
sm_lidmap_reset(void)
{
	cl_qmap_remove_all(sm_GuidToLidMap);
	memset(lidmap, 0, sizeof(LidMap_t) * (STL_GET_UNICAST_LID_MAX() + 1));
	if (sm_lid_resv)
		memset(sm_lid_resv, 0, SM_LID_RESV_BYTES());
	sm_lid_claimed_topop = NULL;

	while (missingDevHead) {
		MissingLidEntry_t *m = missingDevHead->next;
		vs_pool_free(&sm_pool, missingDevHead);
		missingDevHead = m;
	}
	missingDevHead = missingDevTail = NULL;

	return VSTATUS_OK;
}

static void
sm_lidmap_remove_missing(MissingLidEntry_t *m)
{
	if (m->prev)
		m->prev->next = m->next;

	if (m->next)
		m->next->prev = m->prev;

	// update end pointers (next and prev may be NULL)
	if (m == missingDevHead)
		missingDevHead = m->next;
	if (m == missingDevTail)
		missingDevTail = m->prev;
}

/*
 * Update missing device queue with devices that have
 * gone missing since last update call.
 */
Status_t
sm_lidmap_update_missing(void)
{
	cl_map_item_t *it = cl_qmap_head(sm_GuidToLidMap);

	for (; it != cl_qmap_end(sm_GuidToLidMap); it = cl_qmap_next(it)) {
		LidMap_t *lm = (LidMap_t*) cl_qmap_obj((cl_map_obj_t*)it);
		Guid_t guid = (Guid_t) it->key;

		if (lm->newNodep || lm->missing)
			continue;

		/*
		 * VPort LID reservations have no Port_t/newNodep.  A VPort found in
		 * this sweep's VPort map is present and must not be queued for LID
		 * recycling; only VPorts that have vanished become candidates.
		 */
		if (sm_topop && sm_topop->vportMap &&
			cl_qmap_get(sm_topop->vportMap, guid) !=
				cl_qmap_end(sm_topop->vportMap))
			continue;

		MissingLidEntry_t *m = NULL;
		Status_t s = vs_pool_alloc(&sm_pool, sizeof(MissingLidEntry_t), (void*)&m);
		if (s != VSTATUS_OK)
			return s;
		memset(m, 0, sizeof(MissingLidEntry_t));

		// missing entry points to base LID for guid in lidmap
		m->lm = lm;
		if (!missingDevHead)
			missingDevHead = m;

		if (missingDevTail) {
			missingDevTail->next = m;
			m->prev = missingDevTail;
		}

		missingDevTail = m;

		// all lidmap entries for guid share same missing entry
		for (; lm->guid == guid; ++lm)
			lm->missing = m;
	}

	return VSTATUS_OK;
}

/*
 * Forget missing device @c m: unbind its LIDs and any SR-IOV block it owns,
 * and drop it from the missing queue.
 */
static void
sm_lidmap_recycle(MissingLidEntry_t *m)
{
	STL_LID i, start = (m->lm - lidmap);
	STL_LID end = STL_GET_UNICAST_LID_MAX() + 1;
	Guid_t guid = m->lm->guid;

	IB_ENTER(__func__, start, 0, 0, 0);

	cl_qmap_remove_item(sm_GuidToLidMap, &lidmap[start].mapObj.item);
	sm_lidmap_remove_missing(m);
	vs_pool_free(&sm_pool, m);

	sm_lid_release_owned_block(start, guid);
	for (i = start; i < end; ++i) {
		if (lidmap[i].guid != guid)
			break;

		lidmap[i].guid = 0;
		lidmap[i].pass = 0;
		lidmap[i].oldNodep = NULL;
		lidmap[i].newNodep = NULL;
		lidmap[i].newPortp = NULL;
		lidmap[i].missing = NULL;
		memset(&lidmap[i].mapObj, 0, sizeof(lidmap[i].mapObj));
	}

	IB_EXIT(__func__, 0);
}

/*
 * Release the LIDs reserved by the device at the front of the missing
 * device queue and search the updated space for @c delta unassigned LIDs
 * starting on a multiple of @delta.
 *
 * @return 1 if queue has more entries or 0 if it is empty
 */
static int
sm_lidmap_pop_and_search(STL_LID *lid, STL_LID delta)
{
	MissingLidEntry_t *m = missingDevHead;
	STL_LID i, start, end;

	*lid = STL_LID_RESERVED;

	if (!missingDevHead)
		return 0;

	start = (m->lm - lidmap);
	end = STL_GET_UNICAST_LID_MAX() + 1;

	sm_lidmap_recycle(m);

	// There may be unused LIDs prior to start that can make
	// up the LID space; search backwards for lowest available
	// LID
	for (i = start; i > 0; --i) {
		if (!sm_lid_free(i))
			break;
	}

	start = ((i + 1) + (delta - 1)) & (~(delta - 1)); // Round up to nearest multiple of delta

	// Then search forward for other ports in desired LID range
	for (i = start; i < (start + delta) && i < end; ++i) {
		if (!sm_lid_free(i))
			break;
	}

	if (i == (start + delta))
		*lid = start; // all LIDs in range checked, no other ports, success

	return !!(missingDevHead);
}

/*
 * Get expected (exp) (LID,LMC) for @c portp. Expected LID comes from
 * either @c lidmap (if @c portp is in sm_GuidToLidMap) or predefined
 * topology (if lid_strategy == LID_STRATEGY_TOPOLOGY).
 *
 * Will always set @c lmc. Won't set @c lid if expected LID
 * can't be found.
 *
 * @return VSTATUS_OK if lid and lmc are valid (even if lid = 0),
 *   !VSTATUS_OK on runtime error (lid and lmc are invalid)
 */
static Status_t
sm_get_exp_lid_lmc(const Port_t *portp, STL_LID *lid, uint8_t *lmc, Node_t *neighborp)
{
	if (!sm_valid_port(portp) || !lid || !lmc)
		return VSTATUS_ILLPARM;

	Node_t *nodep = portp->portData->nodePtr;
	*lid = STL_LID_RESERVED;
	*lmc = 0;

	// always try to determine the LMC
	if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH &&
		nodep->switchInfo.u2.s.EnhancedPort0) {

		*lmc = sm_config.lmc_e0;
	} else if (nodep->nodeInfo.NodeType == NI_TYPE_CA)
		*lmc = sm_config.lmc;

	if (sm_config.lid_strategy == LID_STRATEGY_TOPOLOGY) {
		ExpectedNode *enodep;
		ExpectedPort *eportp;

		enodep = FindExpectedNodeByNodeGuid(&preDefTopology, nodep->nodeInfo.NodeGUID);

		if (!enodep) {
			enodep = FindExpectedNodeByNodeDesc(&preDefTopology,
				sm_nodeDescString(nodep), nodep->nodeInfo.NodeType);
		}


		if (!enodep)
			return VSTATUS_OK;

		if (!enodep->ports || portp->index >= enodep->portsSize ||
			!enodep->ports[portp->index])
			return VSTATUS_OK;

		eportp = enodep->ports[portp->index];
		*lid = eportp->lid;
		// Predefined topology LMC overrides sm_config.lmc
		*lmc = eportp->lmc;
		return VSTATUS_OK;
	}

	if (sm_config.lid_strategy == LID_STRATEGY_HIERARCHICAL) {
		// Hierarchical LID based on topology.  Cannot be reassigned a different LID.
		*lid = sm_topop->routingModule->funcs.get_hierarchical_lid(sm_topop, nodep, portp);
		if (*lid != STL_LID_RESERVED) {
			return VSTATUS_OK;
		}
		// SM still in the process of discovering the HLIDs, so for now use LLIDs.  HLID
		// assignment is handled post discovery during LID assignment stage.
	}

	if (sm_config.lid_strategy == LID_STRATEGY_SERIAL &&
		nodep->index == 0 && portp->index == sm_config.port &&
		sm_config.lid != STL_LID_RESERVED) {

		*lid = sm_config.lid;
		return VSTATUS_OK;
	}

	// Last chance: try sm_GuidToLidMap
	cl_map_item_t *it;
	it = cl_qmap_get(sm_GuidToLidMap, portp->portData->guid);
	if (it != cl_qmap_end(sm_GuidToLidMap)) {
		LidMap_t *lm = (LidMap_t*) cl_qmap_obj((cl_map_obj_t*)it);
		*lid = (STL_LID)(lm - lidmap);
		return VSTATUS_OK;
	}

	return VSTATUS_OK;
}

/*
 * SR-IOV LID block size for @c portp, or 0 when the port does not get a block:
 * the feature is off (SrIovDeviceGroup unset, SrIov off, LidStrategy not
 * serial), the port is not an HFI port of the SrIovDeviceGroup, it uses LMC
 * path bits, or it is the SM port with a user-specified SM LID.
 */
static uint32_t
sm_sriov_lid_block_size(const Port_t *portp, uint8_t lmc)
{
	Node_t *nodep = portp->portData->nodePtr;
	const char *dgName = sm_config.sriovDeviceGroup.member;
	DGXmlConfig_t *dgc;
	int dgIdx = sm_config.sriovDeviceGroup.dg_index;

	if (!sm_lid_resv || !sm_config.sriov_enabled || dgName[0] == '\0' ||
		sm_config.lid_strategy != LID_STRATEGY_SERIAL ||
		!sm_topop || !sm_topop->vfs_ptr)
		return 0;
	if (!nodep || nodep->nodeInfo.NodeType != NI_TYPE_CA || portp->index == 0 ||
		sm_get_lid_path_bits(sm_topop, lmc) != 0)
		return 0;
	if (nodep->index == 0 && portp->index == sm_config.port &&
		sm_config.lid != STL_LID_RESERVED)
		return 0;

	/* The parse-time index can go stale if a reconfig reorders DeviceGroups. */
	dgc = &sm_topop->vfs_ptr->dg_config;
	if (dgIdx < 0 || dgIdx >= (int)dgc->number_of_dgs || !dgc->dg[dgIdx] ||
		strcmp(dgc->dg[dgIdx]->name, dgName)) {
		for (dgIdx = 0; dgIdx < (int)dgc->number_of_dgs; ++dgIdx) {
			if (dgc->dg[dgIdx] && !strcmp(dgc->dg[dgIdx]->name, dgName))
				break;
		}
		if (dgIdx >= (int)dgc->number_of_dgs)
			return 0;
	}
	if (!isDgMember(dgIdx, portp->portData))
		return 0;

	return sm_config.sriov_lid_block_size;
}

/*
 * TRUE if a port in this sweep's topology other than @c portp (or a VPort of
 * one) reports or holds a LID in [first, last].  After an SM restart lidmap is
 * empty, so this keeps a block from swallowing the LID of a port that has not
 * been processed yet in this sweep.
 */
static void
sm_lid_claim(STL_LID l)
{
	if (l != STL_LID_RESERVED && l <= STL_GET_UNICAST_LID_MAX())
		sm_lid_claimed[l >> 5] |= (1U << (l & 31));
}

/* Rebuild sm_lid_claimed in one fabric pass, at most once per sweep. */
static void
sm_lid_claimed_build(void)
{
	Node_t *np;
	Port_t *pp;
	uint32_t v;

	if (sm_lid_claimed_topop == sm_topop &&
		sm_lid_claimed_pass == topology_passcount)
		return;

	IB_ENTER(__func__, topology_passcount, 0, 0, 0);

	memset(sm_lid_claimed, 0, SM_LID_RESV_BYTES());
	for_all_nodes(sm_topop, np) {
		for_all_end_ports(np, pp) {
			PortData_t *pd;

			if (!sm_valid_port(pp))
				continue;
			pd = pp->portData;
			sm_lid_claim(pd->lid);
			if (!pd->vports)
				continue;
			for (v = 0; v < pd->numVPorts; ++v) {
				const VPort_t *vp = &pd->vports[v];

				if (vp->vportIndex == 0 || !vp->guidValid)
					continue;
				sm_lid_claim(vp->vportInfo.LID);
				sm_lid_claim(vp->lid);
			}
		}
	}
	sm_lid_claimed_topop = sm_topop;
	sm_lid_claimed_pass = topology_passcount;

	IB_EXIT(__func__, 0);
}

static boolean
sm_lid_is_ports_own(const Port_t *portp, STL_LID l)
{
	const PortData_t *pd = portp->portData;
	uint32_t v;

	if (pd->lid == l)
		return TRUE;
	if (!pd->vports)
		return FALSE;
	for (v = 0; v < pd->numVPorts; ++v) {
		const VPort_t *vp = &pd->vports[v];

		if (vp->vportIndex != 0 && vp->guidValid &&
			(vp->vportInfo.LID == l || vp->lid == l))
			return TRUE;
	}
	return FALSE;
}

static boolean
sm_lid_range_claimed_by_other(const Port_t *portp, STL_LID first, STL_LID last)
{
	STL_LID l;

	if (!sm_topop || !sm_lid_claimed)
		return FALSE;

	sm_lid_claimed_build();
	for (l = first; l <= last; ++l) {
		if ((sm_lid_claimed[l >> 5] & (1U << (l & 31))) &&
			!sm_lid_is_ports_own(portp, l))
			return TRUE;
	}

	return FALSE;
}

/* TRUE if lidmap entry @c l is bound to a VPort of @c portp found this sweep. */
static boolean
sm_lid_held_by_own_vport(STL_LID l, const Port_t *portp)
{
	cl_map_item_t *it;

	if (!sm_topop || !sm_topop->vportMap || lidmap[l].guid == 0)
		return FALSE;
	it = cl_qmap_get(sm_topop->vportMap, lidmap[l].guid);
	if (it == cl_qmap_end(sm_topop->vportMap))
		return FALSE;
	return ((VPort_t *)cl_qmap_obj((cl_map_obj_t *)it))->physPortp == portp;
}

/*
 * TRUE if @c portp can own the aligned block of @c size LIDs based at
 * @c base: the base is free or already @c portp's, and every other slot is
 * free, already reserved for @c portp, or held by one of its own VPorts.
 */
static boolean
sm_lid_block_usable(const Port_t *portp, STL_LID base, uint32_t size)
{
	Guid_t guid = portp->portData->guid;
	STL_LID l;

	if (base == STL_LID_RESERVED || (base & (size - 1)) ||
		base + size - 1 > STL_GET_UNICAST_LID_MAX())
		return FALSE;
	if (lidmap[base].guid != 0 && lidmap[base].guid != guid)
		return FALSE;

	/* Steady state: the block is already reserved for this port. */
	if (lidmap[base].guid == guid && sm_lid_block_reserved(base))
		return TRUE;

	for (l = base + 1; l < base + size; ++l) {
		if (sm_lid_reserved(l))
			return FALSE;
		if (lidmap[l].guid != 0 && !sm_lid_held_by_own_vport(l, portp))
			return FALSE;
	}

	return !sm_lid_range_claimed_by_other(portp, base, base + size - 1);
}

/*
 * Find the lowest aligned block of @c size LIDs that is entirely free, or that
 * is free except for the single LID @c guid already holds (so a port can be
 * readdressed into a block that includes its old LID).  Falls back to
 * recycling the LIDs of one missing device, and only one whose release
 * yields a usable block.
 */
static STL_LID
sm_missing_lid_block(const Port_t *portp, MissingLidEntry_t *m, uint32_t size)
{
	Guid_t guid = portp->portData->guid;
	Guid_t mguid = m->lm->guid;
	STL_LID start = m->lm - lidmap;
	STL_LID base = start & ~(size - 1);
	STL_LID l;

	if (base == STL_LID_RESERVED || base + size - 1 > STL_GET_UNICAST_LID_MAX())
		return STL_LID_RESERVED;

	for (l = base; l < base + size; ++l) {
		if (lidmap[l].guid == mguid)
			continue;
		if (sm_lid_reserved(l) && lidmap[base].guid == mguid)
			continue;
		if (!sm_lid_free(l) &&
			!(lidmap[l].guid == guid && !sm_lid_reserved(l)))
			return STL_LID_RESERVED;
	}

	if (sm_lid_range_claimed_by_other(portp, base, base + size - 1))
		return STL_LID_RESERVED;
	return base;
}

static STL_LID
sm_find_lid_block(const Port_t *portp, uint32_t size)
{
	Guid_t guid = portp->portData->guid;
	STL_LID maxLid = STL_GET_UNICAST_LID_MAX();
	STL_LID base, l;
	MissingLidEntry_t *m;

	IB_ENTER(__func__, size, 0, 0, 0);

	for (base = size; base + size - 1 <= maxLid; base += size) {
		for (l = base; l < base + size; ++l) {
			if (!sm_lid_free(l) &&
				!(lidmap[l].guid == guid && !sm_lid_reserved(l)))
				break;
		}
		if (l == base + size &&
			!sm_lid_range_claimed_by_other(portp, base, base + size - 1)) {
			IB_EXIT(__func__, base);
			return base;
		}
	}

	for (m = missingDevHead; m; m = m->next) {
		base = sm_missing_lid_block(portp, m, size);
		if (base == STL_LID_RESERVED)
			continue;
		IB_LOG_INFINI_INFO_FMT(__func__,
			"recycling LIDs of missing port " FMT_U64 " for SR-IOV LID block 0x%x-0x%x",
			m->lm->guid, base, base + size - 1);
		sm_lidmap_recycle(m);
		IB_EXIT(__func__, base);
		return base;
	}

	IB_EXIT(__func__, STL_LID_RESERVED);
	return STL_LID_RESERVED;
}

/*
 * Decide the LID of an SrIovDeviceGroup port before the generic LID checks in
 * sm_update_or_assign_lid().  @c *lidp is the expected or SMA-reported LID.
 *
 * - It is a usable block base: keep it.
 * - It is unusable or unset, or SrIovReassignLids is set: move the port to a
 *   new block (unless no block is free, then fall back to the old behavior).
 *   This includes the SM's own port (e.g. on LID 1, which cannot be a block
 *   base because LID 0 is reserved); a fixed SM <Lid> never gets a block.
 * - Otherwise keep the LID without a block and warn once.
 *
 * Blocks never start at LID 0: sm_lid_block_usable() rejects it and
 * sm_find_lid_block() starts its search at the first non-zero aligned base.
 *
 * @return the block size to reserve after the LID is set, or 0 for none.
 */
static uint32_t
sm_sriov_choose_lid(Port_t *portp, STL_LID *lidp, uint8_t lmc,
	boolean assignIfFail)
{
	uint32_t size;
	Guid_t guid = portp->portData->guid;
	STL_LID lid = *lidp;
	boolean lidOk;
	STL_LID base;

	/*
	 * Discovery (assignIfFail 0) runs before the whole fabric is known, so
	 * blocks are only decided in sweep_resolve, where every port's current
	 * LID can be checked (sm_lid_range_claimed_by_other).
	 */
	if (!assignIfFail)
		return 0;
	size = sm_sriov_lid_block_size(portp, lmc);
	if (!size)
		return 0;

	IB_ENTER(__func__, portp, lid, size, 0);

	if (sm_lid_block_usable(portp, lid, size)) {
		if (sm_config.sm_debug_lid_assign && !sm_lid_block_reserved(lid))
			IB_LOG_INFINI_INFO_FMT(__func__,
				"keep SR-IOV LID block for port " FMT_U64 ": lids 0x%x-0x%x",
				guid, lid, lid + size - 1);
		IB_EXIT(__func__, size);
		return size;
	}

	lidOk = (lid != STL_LID_RESERVED &&
		sm_check_lid(portp, lid, lmc) == LIDCHECK_OK);

	if (!lidOk || sm_config.sriov_reassign_lids) {
		base = sm_find_lid_block(portp, size);
		if (base != STL_LID_RESERVED) {
			/* Free the old LID; the generic code then binds the new base. */
			sm_clear_lid(portp);
			if (lidOk && portp->poportp && portp->state == IB_PORT_ACTIVE)
				portp->poportp->registration.reregisterPending = 1;
			if (lidOk)
				IB_LOG_INFINI_INFO_FMT(__func__,
					"Moving port " FMT_U64 " from LID 0x%x to SR-IOV LID block 0x%x-0x%x",
					guid, lid, base, base + size - 1);
			else if (sm_config.sm_debug_lid_assign)
				IB_LOG_INFINI_INFO_FMT(__func__,
					"allocate SR-IOV LID block for port " FMT_U64 ": lids 0x%x-0x%x",
					guid, base, base + size - 1);
			*lidp = base;
			IB_EXIT(__func__, size);
			return size;
		}
		IB_LOG_WARN_FMT(__func__,
			"No free SR-IOV LID block of %u LIDs for port " FMT_U64
			"; assigning a single LID", size, guid);
		IB_EXIT(__func__, 0);
		return 0;
	}

	if (lidOk && portp->poportp && !portp->poportp->sriovLidBlockWarned) {
		portp->poportp->sriovLidBlockWarned = 1;
		IB_LOG_WARN_FMT(__func__,
			"Port " FMT_U64 " is in SrIovDeviceGroup but its LID 0x%x is not the base"
			" of a free aligned block of %u LIDs; keeping it without a block (VPort"
			" LID checks may be wide).  Set SrIovReassignLids to move it.",
			guid, lid, size);
	}
	IB_EXIT(__func__, 0);
	return 0;
}

/**
 * Check that @c portp->portData->lid a) is in unicast LID range,
 * b) starts on a multiple of 1 << lmc, and c) that ports
 * in the range @c [lid,lid+(1 << lmc)) are either unmapped
 * or already mapped to @c portp.
 */
LidCheck_t
sm_check_lid(const Port_t * portp, STL_LID lid, uint8_t lmc)
{
	int shift = sm_get_lid_path_bits(sm_topop, lmc);
	// lid must be within legal range
	if (lid < STL_LID_UNICAST_BEGIN ||
		lid > STL_GET_UNICAST_LID_MAX()) {

		// SM still in the process of discovering the HLIDs.  The HLID
		// for a CA will always be STL_LID_RESERVED.  HLID assignment to all CAs
		// is handled post discovery during LID assignment stage.
		// The HLID for a CA is essentially a linear LID (LLID), so continue
		// LID assignment process.
		if (sm_config.lid_strategy == LID_STRATEGY_HIERARCHICAL &&
			lid > STL_GET_UNICAST_LID_MAX()) {
			IB_LOG_ERROR_FMT(__func__, "LID 0x%x out of range for node %s (max 0x%x)",
					lid, sm_nodeDescString(portp->portData->nodePtr),
					STL_GET_UNICAST_LID_MAX());
		}
		return LIDCHECK_OUTOFRANGE;
	}

	if (lid % (1<< shift) != 0)
		return LIDCHECK_OFFLMC;

	STL_LID endLid = lid + (1 << shift);
	if (endLid > (STL_GET_UNICAST_LID_MAX() + 1))
		return LIDCHECK_OUTOFRANGE;

	STL_LID i;
	for (i = lid; i < endLid; ++i) {
		if (lidmap[i].guid != 0 && lidmap[i].guid != portp->portData->guid)
			return LIDCHECK_UNAVAIL;
		if (!sm_lid_resv_allows(i, portp->portData->guid))
			return LIDCHECK_UNAVAIL;
	}

	return LIDCHECK_OK;
}

/**
 * Update LID in lidmap or assign a new LID to @c portp. Clear port<->LID(s) association if
 * @c portp can't be updated or a new one can't be assigned.
 *
 * @param assignIfFail - if current LID cannot be updated, try to find and assign a new LID
 * @param newLidCount [out] - number of newly-registered LIDs
 *
 */
Status_t
sm_update_or_assign_lid(Port_t *portp, boolean assignIfFail, int *newLidCount, Node_t *neighborp)
{
	Node_t *nodep;
	STL_LID testLid = STL_LID_RESERVED;
	uint8_t testLmc;
	if (!sm_valid_port(portp))
		return VSTATUS_ILLPARM;

	nodep = portp->portData->nodePtr;
	boolean evict = (nodep->index == 0 && portp->index == sm_config.port);

	if (newLidCount)
		*newLidCount = 0;

	// Try expected LID (predefined topology, sm_config.lid for SM port,
	// or LID from sm_GuidToLidMap) first
	if (sm_get_exp_lid_lmc(portp, &testLid, &testLmc, neighborp) != VSTATUS_OK) {
		sm_clear_lid(portp);
		return VSTATUS_BAD;
	}

	if (testLid == STL_LID_RESERVED) {
		if (sm_config.lid_strategy == LID_STRATEGY_TOPOLOGY) {
			sm_clear_lid(portp);
			return VSTATUS_BAD;
		}

 		if (sm_config.lid_strategy == LID_STRATEGY_HIERARCHICAL) {
 			sm_clear_lid(portp);
 			return VSTATUS_BAD;
 		}

		// Try SMA-reported LID next
		if (portp->portData->lid != STL_LID_RESERVED)
			testLid = portp->portData->lid;
	}

	// SrIovDeviceGroup ports: keep or pick the base of an SR-IOV LID block.
	// Returns 0 (no change to testLid) for every other port.
	uint32_t sriovBlock = sm_sriov_choose_lid(portp, &testLid, testLmc,
		assignIfFail);
	STL_LID sriovBase = testLid;

	LidCheck_t lc = sm_check_lid(portp, testLid, testLmc);
	if (lc != LIDCHECK_OK) {
		testLid = STL_LID_RESERVED;
		sm_clear_lid(portp);
		if (nodep->index == 0 && portp->index == sm_config.port)
			sm_lid = STL_LID_RESERVED;

		if (!assignIfFail ||
			sm_config.lid_strategy == LID_STRATEGY_TOPOLOGY) {
			// Expected LID not available, nothing else to do
		if (sm_config.lid_strategy == LID_STRATEGY_TOPOLOGY)
				IB_LOG_WARN_FMT(__func__, "Expected LID not available for node %s, node guid "
							FMT_U64, sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID);
			return VSTATUS_BAD;
		}

 		if (sm_config.lid_strategy == LID_STRATEGY_HIERARCHICAL) {
 			// Expected LID not available, nothing else to do
 			IB_LOG_ERROR_FMT(__func__, "Expected LID not available for node %s, node guid "
 							FMT_U64, sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID);
 			return VSTATUS_BAD;
 		}

		// Try to find new LID. For SM port, use sm_config.lid if specified
		if (nodep->index == 0 && portp->index == sm_config.port && sm_config.lid != STL_LID_RESERVED)
			testLid = sm_config.lid;
		else
			testLid = sm_find_next_lid(testLmc);

		if (testLid == STL_LID_RESERVED) {
			if (!evict)
				return VSTATUS_BAD;
			testLid = (1 << testLmc);
		}

		// Prevent SM from getting locked out of LID space - evict ports
		// from first LID for testLmc
		if (evict) {
			STL_LID i = testLid;
			STL_LID endLid = i + (1 << testLmc);
			for (; i < endLid; ++i) {
				if (lidmap[i].newPortp)
					sm_clear_lid(lidmap[i].newPortp);
			}
		}
	}

	// Update or assign
	int lidCount = sm_set_lid(portp, testLid, testLmc);
	if (lidCount < 0) {
		sm_clear_lid(portp);
		return VSTATUS_BAD;
	}

	if (newLidCount)
		*newLidCount = lidCount;

	if (nodep->index == 0 && portp->index == sm_config.port)
		sm_lid = testLid;

	if (sriovBlock && testLid == sriovBase) {
		sm_lid_reserve_block(testLid, sriovBlock);
		if (portp->poportp)
			portp->poportp->sriovLidBlockWarned = 0;
	}

	return VSTATUS_OK;
}

int
sm_set_lid(Port_t * portp, STL_LID lid, uint8_t lmc)
{
	int newLidCount = 0;

	if (lid < UNICAST_LID_MIN || lid > STL_GET_UNICAST_LID_MAX())
		return -1;

	STL_LID endLid = lid + (1 << sm_get_lid_path_bits(sm_topop, lmc));

	// only do availability and bounds checks here. Up to caller
	// to do things like LID is modulo LMC, topology-based LID
	// assignment, etc.
	if (endLid > (STL_GET_UNICAST_LID_MAX() + 1))
		return -1;

	STL_LID i;
	// check availability
	for (i = lid; i < endLid; ++i) {
		if (lidmap[i].guid != 0 && lidmap[i].guid != portp->portData->guid)
			return -1;
		if (!sm_lid_resv_allows(i, portp->portData->guid))
			return -1;
	}

	// portp<->LID(s) mapping will either be updated or cleared
	// Either way portp won't be missing any longer
	if (lidmap[lid].missing) {
		sm_lidmap_remove_missing(lidmap[lid].missing);
		vs_pool_free(&sm_pool, lidmap[lid].missing);
		lidmap[lid].missing = NULL;
	}

	// TODO in case of GUID moving, is it possible to 'move' map object
	// without removing and re-inserting?
	// If guid is already in map but base LID has changed, remove
	// and re-insert into sm_GuidToLidMap
	cl_map_item_t *it = cl_qmap_get(sm_GuidToLidMap, portp->portData->guid);
	if (it != &lidmap[lid].mapObj.item && it != cl_qmap_end(sm_GuidToLidMap)) {
		sm_lid_release_owned_block((STL_LID)((LidMap_t *)
			cl_qmap_obj((cl_map_obj_t *)it) - lidmap), portp->portData->guid);
		cl_qmap_remove_item(sm_GuidToLidMap, it);
	}

	if (cl_qmap_insert(sm_GuidToLidMap, portp->portData->guid,
		&lidmap[lid].mapObj.item) != &lidmap[lid].mapObj.item)
		return -1;

	cl_qmap_set_obj(&lidmap[lid].mapObj, &lidmap[lid]);

	// then update entries
	for (i = lid; i < endLid; ++i) {
		if (lidmap[i].guid == 0)
			++newLidCount;

		lidmap[i].guid = portp->portData->guid;
		lidmap[i].pass = topology_passcount + 1;
		lidmap[i].newNodep = portp->portData->nodePtr;
		lidmap[i].newPortp = portp;
		lidmap[i].missing = NULL;
	}

#if 0
	// And handle LMC downsize
	for (i = endLid; i <= STL_GET_UNICAST_LID_MAX(); ++i) {
		if (lidmap[i].guid != portp->portData->guid)
			break;
		memset(&lidmap[i], 0, sizeof(LidMap_t));
	}
#endif

	portp->portData->lid = lid;
	portp->portData->lmc = lmc;

	portp->portData->portLidsEnd = portp->portData->lid + (1 << sm_get_lid_path_bits(sm_topop, lmc));

	return newLidCount;
}

Status_t
mai_stl_reply(IBhandle_t fd, Mai_t * maip, uint32_t attriblen)
{
	STL_LID  lid;
	uint32_t datalen = attriblen;
	Status_t status;
	// Mai_t drmad;

	IB_ENTER(__func__, fd, maip, 0, 0);

//
//  We need to determine which kind of MAD this was.
//  For a DR MAD, we need to do:
//      1) set the 'D' bit
//      2) set the reply method
//      3) set maip->port = sm_config.port
//      4) decrement the hopPointer
//  For a LR MAD, we need to do:
//      1) swap the DLID with the SLID
//      2) set the reply method
//      3) set maip->port = sm_config.port
//
	maip->addrInfo.destqp &= 0x00ffffff;

	if ((maip->base.method == MAD_CM_GET)
		|| (maip->base.method == MAD_CM_SET)) {
		maip->base.method = MAD_CM_GET_RESP;
		INCREMENT_COUNTER(smCounterTxGetRespSmInfo);
	} else if (maip->base.method == MAD_CM_TRAP) {
		maip->base.method = MAD_CM_TRAP_REPRESS;
        // Adjust the PKEY to PKEY_M, because the SMA has sent the trap
        // with a PKEY value of PKEY_m 
        maip->addrInfo.pkey = STL_DEFAULT_FM_PKEY;
		INCREMENT_COUNTER(smCounterTrapsRepressed);
	} else {
		maip->base.method |= MAD_CM_REPLY;
	}

	if (maip->base.mclass == MAD_CV_SUBN_DR) {
		INCREMENT_COUNTER(smCounterDirectRoutePackets);
		maip->base.status |= MAD_STATUS_D_BIT;
		maip->port = sm_config.port;
		datalen += STL_SMP_DR_HDR_LEN;
	} else if (maip->base.mclass == MAD_CV_SUBN_LR) {
		INCREMENT_COUNTER(smCounterLidRoutedPackets);
		lid = maip->addrInfo.dlid;
		maip->addrInfo.dlid = maip->addrInfo.slid;
		maip->addrInfo.slid = lid;
		maip->port = sm_config.port;
		datalen += STL_SMP_LR_HDR_LEN;
	} else {
		IB_LOG_ERROR("invalid mclass:", maip->base.mclass);
	}

//
//  Send the MAD out.
//
	INCREMENT_COUNTER(smCounterSmPacketTransmits);
	if ((status = mai_stl_send(fd, maip, &datalen)) != VSTATUS_OK)
		IB_LOG_ERRORRC("mai_stl_reply failed rc:", status);

	IB_EXIT(__func__, status);
	return (status);
}


Status_t
mai_reply(IBhandle_t fd, Mai_t * maip)
{
	STL_LID  lid;
	Status_t status;
	// Mai_t drmad;

	IB_ENTER(__func__, fd, maip, 0, 0);

//
//  We need to determine which kind of MAD this was.
//  For a DR MAD, we need to do:
//      1) set the 'D' bit
//      2) set the reply method
//      3) set maip->port = sm_config.port
//      4) decrement the hopPointer
//  For a LR MAD, we need to do:
//      1) swap the DLID with the SLID
//      2) set the reply method
//      3) set maip->port = sm_config.port
//
	maip->addrInfo.destqp &= 0x00ffffff;

	if ((maip->base.method == MAD_CM_GET)
		|| (maip->base.method == MAD_CM_SET)) {
		maip->base.method = MAD_CM_GET_RESP;
		INCREMENT_COUNTER(smCounterTxGetRespSmInfo);
	} else if (maip->base.method == MAD_CM_TRAP) {
		maip->base.method = MAD_CM_TRAP_REPRESS;
        // Adjust the PKEY to PKEY_M, because the SMA has sent the trap
        // with a PKEY value of PKEY_m 
        maip->addrInfo.pkey = STL_DEFAULT_FM_PKEY;
		INCREMENT_COUNTER(smCounterTrapsRepressed);
	} else {
		maip->base.method |= MAD_CM_REPLY;
	}

	if (maip->base.mclass == MAD_CV_SUBN_DR) {
		INCREMENT_COUNTER(smCounterDirectRoutePackets);
		maip->base.status |= MAD_STATUS_D_BIT;
		maip->port = sm_config.port;
	} else if (maip->base.mclass == MAD_CV_SUBN_LR) {
		INCREMENT_COUNTER(smCounterLidRoutedPackets);
		lid = maip->addrInfo.dlid;
		maip->addrInfo.dlid = maip->addrInfo.slid;
		maip->addrInfo.slid = lid;
		maip->port = sm_config.port;
	} else {
		IB_LOG_ERROR("invalid mclass:", maip->base.mclass);
	}

//
//  Send the MAD out.
//
	INCREMENT_COUNTER(smCounterSmPacketTransmits);
	if ((status = mai_send(fd, maip)) != VSTATUS_OK)
		IB_LOG_ERRORRC("mai_send failed rc:", status);

	IB_EXIT(__func__, status);
	return (status);
}

/*
 * Sends an entire LFT to a single node, using either LR or DR MADs.
 *
 * MADs may contain up to sm_config.lft_multi_block LFT entries each.
 *
 */
Status_t
sm_send_lft(Topology_t * topop, Node_t * cnp)
{
	uint16_t currentSet;
	STL_LID  currentLid;
	uint16_t numBlocks = 1;
	Status_t status = VSTATUS_OK;
	Port_t *swportp;
	uint32_t amod;
	SmpAddr_t addr;
	const uint16_t lids_per_mad = sm_config.lft_multi_block * MAX_LFT_ELEMENTS_BLOCK;

	if (sm_IsLftFgarEnable(cnp))
		return sm_send_lft_sdr_fgar(topop, cnp);

	swportp = sm_get_port(cnp, 0);
	if (!sm_valid_port(swportp)) {
		IB_LOG_WARN_FMT(__func__, "Failed to get Port 0 of Switch " FMT_U64,
						cnp->nodeInfo.NodeGUID);
		return VSTATUS_BAD;
	}

	for (currentSet = 0, currentLid = 0; currentLid <= topop->maxLid;
		 currentSet += sm_config.lft_multi_block, currentLid += lids_per_mad) {
		numBlocks =
			(currentLid + lids_per_mad <=
			 topop->maxLid) ? sm_config.lft_multi_block : sm_config.lft_multi_block -
			(lids_per_mad - (topop->maxLid - currentLid + 1)) / MAX_LFT_ELEMENTS_BLOCK;

		amod = (numBlocks << 24) | currentSet;

		smp_addr_set_stl_lr(topop, sm_lid, swportp->portData->lid, swportp, &addr);

		status = SM_Set_LFT_Dispatch(fd_topology, amod, &addr,
									(STL_LINEAR_FORWARDING_TABLE *) &cnp->lft[currentLid], numBlocks, sm_config.mkey, cnp,
									&sm_asyncDispatch);
		if (status != VSTATUS_OK) {
			IB_LOG_ERROR_FMT(__func__, "Failed to setup Linear Forwarding "
							 "Table for LIDs 0x%.8X through 0x%.8X on switch %s, node guid "
							 FMT_U64 ", index %d, with rc 0x%.8X",
							 currentLid, currentLid + numBlocks * MAX_LFT_ELEMENTS_BLOCK - 1,
							 sm_nodeDescString(cnp), cnp->nodeInfo.NodeGUID, cnp->index,
							 status);
			break;
		}
	}

	return (status);
}

Status_t
sm_setup_lft_block(Topology_t * topop, Node_t * switchp, STL_LID lid_entry, SmpAddr_t * addr)
{
	Status_t status;
	uint16_t numBlocks = 1;
	int block;
	STL_LID start_lid;
	uint32_t amod;

	if (sm_IsLftFgarEnable(switchp)) {
		status = sm_setup_lft_sdr_fgar_lft_block(topop, switchp, lid_entry, addr);
		if (status != VSTATUS_OK) {
			IB_LOG_ERROR_FMT(__func__, "Failed to setup SDR FGAR LFT Block for switch %s, node guid "
							 FMT_U64 ", index %d, with rc 0x%.8X",
							 sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID,
							 switchp->index, status);
		}
		return status;
	}

	/* program the full LFT but write only the LFT blocks that correspond to the LID entry */

	/* program the LFT block that contains the LID entry */
	block = lid_entry >> 6;
	start_lid = lid_entry & ~0x3f;

//  IB_LOG_INFINI_INFO_FMT(__func__,
//         "lid_entry %d start_lid 0x%x block %d calculating lft for node "FMT_U64,
//          lid_entry, start_lid, block,  switchp->nodeInfo.NodeGUID);


//  IB_LOG_INFINI_INFO_FMT(__func__,
//         "writing lft for node "FMT_U64": lid %d, block %d",
//         switchp->nodeInfo.NodeGUID, lid, lid >> 6);

//  IB_LOG_INFINI_INFO_FMT(__func__, "For switch "FMT_U64" path[0] %d path[1] %d",
//          switchp->nodeInfo.NodeGUID, path[0], path[1]);

	amod = (numBlocks << 24) | block;
	status = SM_Set_LFT(fd_topology, amod, addr,
		(STL_LINEAR_FORWARDING_TABLE *) & switchp->lft[start_lid], sm_config.mkey);

	if (status != VSTATUS_OK) {
		IB_LOG_ERROR_FMT(__func__, "Failed to setup Linear Forwarding Table "
						 "for LIDs 0x%.8X through 0x%.8X on switch %s, node guid " FMT_U64 ", "
						 "index %d, with rc 0x%.8X",
						 start_lid, start_lid+64, sm_nodeDescString(switchp),
						 switchp->nodeInfo.NodeGUID, switchp->index, status);
		return status;
	}

	return status;
}

Status_t sm_Node_init_lft(Node_t * switchp, size_t * outSize)
{
	if (switchp->nodeInfo.NodeType != NI_TYPE_SWITCH ||
		switchp->switchInfo.LinearFDBCap == 0) {
		// If we are in sm_Node_init_lft, and the node
		// is not a switch, or if it is a switch with
		// no LFT, then the node is bad.
		return VSTATUS_BAD;
	}

	if (switchp->lft) {
		vs_pool_free(&sm_pool, switchp->lft);
		switchp->lft = 0;
		if (outSize)
			*outSize = 0;
	}

	size_t sizeLft = sizeof(PORT) * ROUNDUP(switchp->switchInfo.LinearFDBTop+1, MAX_LFT_ELEMENTS_BLOCK);

	Status_t s = vs_pool_alloc(&sm_pool, sizeLft, (void**)&switchp->lft);
	if (s == VSTATUS_OK && switchp->lft) {
		memset((void *)switchp->lft, 0xff, sizeLft);
		if (outSize)
			*outSize = sizeLft;
		return s;
	}

	if (outSize)
		*outSize = 0;

	IB_LOG_ERROR_FMT(__func__,
		"Unable to allocate %"PRISZT" LFT memory for node \"%s\", nodeGuid "FMT_U64,
		sizeLft, switchp->nodeDesc.NodeString, switchp->nodeInfo.NodeGUID);

	return s;
}

Status_t
sm_calculate_lft(Topology_t * topop, Node_t * switchp)
{
	Status_t status = VSTATUS_OK;
	Node_t *nodep;
	Port_t *portp;
	STL_LID currentLid;
	uint8_t xftPorts[128];

	if (sm_config.sm_debug_routing)
		IB_LOG_INFINI_INFO_FMT(__func__, "switch %s", switchp->nodeDesc.NodeString);

	status = sm_Node_init_lft(switchp, NULL);
	if (status != VSTATUS_OK) {
		IB_FATAL_ERROR_NODUMP
			("sm_calculate_lft: CAN'T ALLOCATE SPACE FOR NODE'S LFT;  OUT OF MEMORY IN SM MEMORY POOL!  TOO MANY NODES!!");
		return status;
	}

	// Initialize port group top prior to setting up groups.
	switchp->switchInfo.PortGroupTop = 0;

	for_all_nodes(topop, nodep) {
		for_all_end_ports(nodep, portp) {
			if (sm_valid_port(portp) && portp->state > IB_PORT_DOWN) {
				if (!sm_valid_port_neighbor(portp)) continue;

				if (portp->portData->lmc > 0) {
					IB_LOG_VERBOSE_FMT(__func__,
							"Setting up Linear Forwarding Table for node[%d] %s, port[%d]"FMT_PN", LMC=%d.",
							nodep->index, sm_nodeDescString(nodep), portp->index,
							sm_GetLogPortName(portp), portp->portData->lmc);
				}
				status = topop->routingModule->funcs.setup_xft(topop, switchp, nodep, portp, xftPorts);
				if (status != VSTATUS_OK) {
					IB_LOG_ERROR_FMT(__func__, "Failed to setup xft for %s (0x%"PRIx64")",
							nodep->nodeDesc.NodeString, nodep->nodeInfo.NodeGUID);
					return status;
				}

				for_all_port_lids(portp, currentLid) {
					switchp->lft[currentLid] =
						sm_routing_get_lft_port_entry(switchp, currentLid,
							xftPorts[currentLid - portp->portData->lid]);
				}
			}

			if (topop->routingModule->funcs.setup_pgs && nodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {
				status = topop->routingModule->funcs.setup_pgs(topop, switchp, nodep);
				if (status != VSTATUS_OK) {
					IB_LOG_ERROR_FMT(__func__, "Failed to setup port groups for %s (0x%"PRIx64")",
							nodep->nodeDesc.NodeString, nodep->nodeInfo.NodeGUID);
					return status;
				}
			}
		}
	}

	/*
	 * VPort LIDs have no Port_t of their own, so the physical-port loop above
	 * does not route them.  This function builds the root switch and new
	 * switch LFTs, and runs when VPorts first appear after the full rebalance
	 * in sm_calculate_all_lfts() has already happened, so patch them here too.
	 */
	status = sm_routing_patch_vport_lfts(topop, switchp);
	if (status != VSTATUS_OK)
		return status;

	switchp->routingRecalculated = 1;

	return VSTATUS_OK;
}

/*
 * Use DR or LRDR to send just enough of the LFT to allow the target switch to 
 * communicate with the SM.
 */
Status_t
sm_write_minimal_lft_blocks(Topology_t * topop, Node_t * switchp, SmpAddr_t * addr)
{
	Status_t status;
	Port_t *swportp;

//  IB_LOG_INFINI_INFO_FMT(__func__, "ALLOC LFT switchp guid "FMT_U64" lft %x lfttop %d",
//              switchp->nodeInfo.NodeGUID, switchp->lft, switchp->switchInfo.LinearFDBTop);

	/* setup LFT block that contains the SM LID */
	if ((status =
		 sm_setup_lft_block(topop, switchp, sm_lid, addr)) == VSTATUS_OK) {
		swportp = sm_get_port(switchp, 0);
		if (!sm_valid_port(swportp)) {
			IB_LOG_WARN_FMT(__func__,
							"Failed to get Port 0 of Switch " FMT_U64,
							switchp->nodeInfo.NodeGUID);
			return VSTATUS_BAD;
		}
		/* Need to program switch LID only if it is NOT in the same block as the SM LID */
		if ((sm_lid >> 6) != (swportp->portData->lid >> 6)) {
			status =
				sm_setup_lft_block(topop, switchp, swportp->portData->lid, addr);
		}
	}

	return status;
}

/*
 * Send the LFTs to a set of switches.
 *
 * MADs may contain up to sm_config.lft_multi_block LFT entries each.
 *
 * For each switch, we only actually send the LFT if the we need a rebalance.
 */
Status_t
sm_write_full_lfts_by_block_LR(Topology_t * topop, SwitchList_t * swlist, int rebalance)
{
	Status_t status = VSTATUS_OK;
	SwitchList_t *sw;
	Node_t *switchp;
	Port_t *swportp;
	int block;
	int sent_lft_sets = 0;
	uint16_t numBlocks = 1;
	uint32_t amod;
	SmpAddr_t addr;

	// LFTs are already calculated
	// Write the LFT blocks for this switch list

	for (block = 0; block <= (topop->maxLid / MAX_LFT_ELEMENTS_BLOCK);
		 block += sm_config.lft_multi_block) {
		// IB_LOG_INFINI_INFO_FMT(__func__, "block %d topop->maxLid %d",
		// block, topop->maxLid);

		// If we're not doing multi-block avoid re-sending LFT block of SM LID.
		// If we ARE doing multi-block, that's already a bigger savings.
		if (sm_config.lft_multi_block == 1 && block == (sm_lid / MAX_LFT_ELEMENTS_BLOCK)) {
			continue;			/* SM lid block is already programmed in the switch */
		}
		for_switch_list_switches(swlist, sw) {
			switchp = sw->switchp;
			// If this is an old switch, and we don't need a rebalance, skip it.
			if (bitset_test(&old_switchesInUse, switchp->swIdx) &&
				!sm_config.force_rebalance && !rebalance)
				continue;
			swportp = sm_get_port(switchp, 0);
			if (!sm_valid_port(swportp)) {
				IB_LOG_WARN_FMT(__func__,
								"Failed to get Port 0 of Switch " FMT_U64,
								switchp->nodeInfo.NodeGUID);
				status = VSTATUS_BAD;
				goto clearDispatch;
			}
			if (sm_config.sm_debug_routing)
				IB_LOG_INFINI_INFO_FMT(__func__,
					"setting block %d for switch %s", block, sm_nodeDescString(switchp));

			numBlocks =
				(block + sm_config.lft_multi_block - 1 <=
				 (topop->maxLid /
				  MAX_LFT_ELEMENTS_BLOCK)) ? sm_config.lft_multi_block : (topop->maxLid /
																		  MAX_LFT_ELEMENTS_BLOCK)
				- block + 1;

			// If we're not doing multi-block avoid re-sending LFT block of switch 
			// LID. If we ARE doing multi-block, that's already a bigger savings.
			if (numBlocks == 1 && block == (swportp->portData->lid / MAX_LFT_ELEMENTS_BLOCK)) {
				continue;		/* switch lid block is already programmed in the switch */
			}

			amod = (numBlocks << 24) | block;

			smp_addr_set_stl_lr(topop, sm_lid, swportp->portData->lid, swportp, &addr);

			status = SM_Set_LFT_Dispatch(fd_topology, amod, &addr,
										(STL_LINEAR_FORWARDING_TABLE *) & switchp->lft[block * MAX_LFT_ELEMENTS_BLOCK],
										numBlocks, sm_config.mkey, switchp, &sm_asyncDispatch);
			sent_lft_sets = 1;
			if (status != VSTATUS_OK) {
				IB_LOG_ERROR_FMT(__func__,
								 "Failed to setup Linear Forwarding Table "
								 "for blocks [%d %d] on switch %s, node guid " FMT_U64 ", "
								 "index %d, with rc 0x%.8X", block, block + numBlocks - 1,
								 sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID,
								 switchp->index, status);
				goto clearDispatch;
			}
		}
	}

clearDispatch:
	if (!sent_lft_sets)
		return status;

	if (status != VSTATUS_OK) {
		sm_dispatch_clear(&sm_asyncDispatch);
	} else {
		status = sm_dispatch_wait(&sm_asyncDispatch);
		if (status != VSTATUS_OK) {
			sm_dispatch_clear(&sm_asyncDispatch);
			IB_LOG_INFINI_INFORC
				("sm_setup_full_lft_blocks: failed to service the dispatch queue for full LFT programming rc:",
				 status);
		}
	}

	return status;
}

Status_t
sm_setup_lft(Topology_t * topop, Node_t * cnp)
{
	Status_t status = VSTATUS_OK;

	IB_ENTER(__func__, topop, cnp, 0, 0);

	if (sm_config.sm_debug_routing)
		IB_LOG_INFINI_INFO_FMT(__func__, "setting routing for %s", sm_nodeDescString(cnp));

	if ((status = topop->routingModule->funcs.calculate_routes(sm_topop, cnp)) != VSTATUS_OK)
		return status;

	// update lft to include loop paths for loop test
	(void) loopTest_userexit_updateLft(topop, cnp);

//
//  JSY - we need (during discovery) to bound the max LFT so that the
//  intersection of all switches contains the entire LFT range.
//
	status = sm_send_lft(topop, cnp);

	IB_EXIT(__func__, status);
	return status;
}

/*
 * Rewrite parts of the LFT.
 *
 */
Status_t
sm_send_partial_lft(Topology_t * topop, Node_t * cnp, bitset_t * lftBlocks)
{
	STL_LID currentLid=0;
	uint16_t numBlocks = 0;
	int currentBlk, firstBlkInSend=0;
	Status_t status = VSTATUS_OK;
	Port_t *swportp;
	uint32_t amod;
	SmpAddr_t addr;

	IB_ENTER(__func__, topop, cnp, 0, 0);

	swportp = sm_get_port(cnp, 0);
	if (!sm_valid_port(swportp)) {
		IB_LOG_WARN_FMT(__func__, "Failed to get Port 0 of Switch " FMT_U64,
						cnp->nodeInfo.NodeGUID);
		return VSTATUS_BAD;
	}

	for (currentBlk = bitset_find_first_one(lftBlocks); currentBlk > -1;
		 currentBlk = bitset_find_next_one(lftBlocks, currentBlk + 1)) {
		IB_LOG_INFO_FMT(__func__, "Partial for %s block %d",
		 sm_nodeDescString(cnp), currentBlk);

		if (numBlocks == 0) {
			firstBlkInSend = currentBlk;
			currentLid = currentBlk * LFTABLE_LIST_COUNT;
		}

		numBlocks++;

		// Send if next block not included or max blocks per send reached
		if (!bitset_test(lftBlocks, currentBlk+1) ||
			(numBlocks >= sm_config.lft_multi_block)) {
			IB_LOG_INFO_FMT(__func__, "Sending LFT for LIDs "
			 "0x%.8X through 0x%.8X on switch %s numBlocks %d", currentLid, numBlocks *(currentLid + 63),
			 sm_nodeDescString(cnp), numBlocks);

			amod = (numBlocks << 24) | firstBlkInSend;

			smp_addr_set_stl_lr(topop, sm_lid, swportp->portData->lid, swportp, &addr);

			status = SM_Set_LFT_Dispatch(fd_topology, amod, &addr,
										(STL_LINEAR_FORWARDING_TABLE *) & cnp->
										lft[currentLid], numBlocks, sm_config.mkey, cnp,
										&sm_asyncDispatch);

			if (status != VSTATUS_OK) {
				IB_LOG_ERROR_FMT(__func__,
							 	"Failed to setup Linear Forwarding Table for LIDs "
							 	"0x%.8X through 0x%.8X on switch %s, node guid " FMT_U64
							 	", index %d, with " "rc 0x%.8X", currentLid, currentLid + 63,
							 	sm_nodeDescString(cnp), cnp->nodeInfo.NodeGUID, cnp->index,
							 	status);
				break;
			}
			numBlocks = 0;
		}
	}

	IB_EXIT(__func__, status);
	return (status);
}


Status_t
sm_setup_lft_deltas(Topology_t * oldtp, Topology_t * newtp, Node_t * cnp)
{

	STL_LID currentLid;
	uint16_t curBlock;
	Node_t *nodep;
	Port_t *portp, *portInUse;
	Status_t status;
	uint8_t xftPorts[128];
	bitset_t lidBlocks;
	int i, optSend = 0;

	IB_ENTER(__func__, newtp, cnp, 0, 0);

	optSend = bitset_init(&sm_pool, &lidBlocks, newtp->maxLid / LFTABLE_LIST_COUNT + 1);
	if (!optSend) {
		IB_LOG_INFINI_INFO("Can't allocate space for lidblock map, size= ",
						   newtp->maxLid / LFTABLE_LIST_COUNT + 1);
	}

	curBlock = 0xffff;
	for (currentLid = 0; currentLid <= newtp->maxLid; currentLid++) {
		if (cnp->lft[currentLid] == 0xff)
			continue;

		if (!lidmap[currentLid].newNodep) {
			if (lidmap[currentLid].oldNodep &&
				(lidmap[currentLid].oldNodep->nodeInfo.NodeType != NI_TYPE_SWITCH)) {
				portInUse = sm_get_port(cnp, cnp->lft[currentLid]);
				if (sm_valid_port(portInUse)
					&& portInUse->portData->lidsRouted > 0) {
					portInUse->portData->lidsRouted--;
				}
			}

			cnp->lft[currentLid] = 0xff;

			if (optSend && (curBlock != currentLid / LFTABLE_LIST_COUNT)) {
				// Set lft block num
				curBlock = currentLid / LFTABLE_LIST_COUNT;
				bitset_set(&lidBlocks, curBlock);
			}
		}
	}

	for (i = bitset_find_first_one(&new_endnodesInUse); i >= 0;
		 i = bitset_find_next_one(&new_endnodesInUse, i + 1)) {

		nodep = sm_find_node(newtp, i);
		if (!nodep) {
			IB_LOG_ERROR0("node not found");
			continue;
		}
		for_all_end_ports(nodep, portp) {
			if (sm_valid_port(portp) && portp->state > IB_PORT_DOWN) {
				newtp->routingModule->funcs.setup_xft(newtp, cnp, nodep, portp, xftPorts);
				curBlock = 0xffff;
				for_all_port_lids(portp, currentLid) {
					cnp->lft[currentLid] =
						sm_routing_get_lft_port_entry(cnp, currentLid,
							xftPorts[currentLid - portp->portData->lid]);

					if (optSend && (curBlock != currentLid / LFTABLE_LIST_COUNT)) {
						// Set lft block num
						curBlock = currentLid / LFTABLE_LIST_COUNT;
						bitset_set(&lidBlocks, curBlock);
					}
				}
			}
		}
		if (newtp->routingModule->funcs.setup_pgs) {
			status = newtp->routingModule->funcs.setup_pgs(newtp, cnp, nodep);
		}
	}

	// update lft to include loop paths for loop test
	(void) loopTest_userexit_updateLft(newtp, cnp);

	/* Blocks whose VPort entries changed must be included in the partial send. */
	status = sm_routing_patch_vport_lfts_blocks(newtp, cnp, optSend ? &lidBlocks : NULL);
	if (status != VSTATUS_OK) {
		if (optSend)
			bitset_free(&lidBlocks);
		IB_EXIT(__func__, status);
		return status;
	}

	if (optSend && !esmLoopTestOn) {
		status = sm_send_partial_lft(newtp, cnp, &lidBlocks);
	} else {
		status = sm_send_lft(newtp, cnp);
	}

	if (optSend) {
		bitset_free(&lidBlocks);
	}

	IB_EXIT(__func__, status);
	return (status);
}

Status_t
sm_port_init_changes(Port_t * portp)
{
	if (!sm_valid_port(portp))
		return VSTATUS_BAD;

	if (portp->portData->changes.slsc || portp->portData->changes.scsl || portp->portData->dirty.init)
		return VSTATUS_BAD;

	portp->portData->dirty.init = 1;

	return VSTATUS_OK;
}

void
sm_port_release_changes(Port_t * portp)
{
	if (!sm_valid_port(portp) || !portp->portData->dirty.init)
		return;

	// All data pointed to by changes is assumed to be on the stack
	// and doesn't need to be freed here now
	memset(&portp->portData->changes, 0, sizeof(portp->portData->changes));
	memset(&portp->portData->dirty, 0, sizeof(portp->portData->dirty));
}

void
sm_node_release_changes(Node_t * nodep)
{
	Port_t * portp;
	for_all_ports(nodep, portp) {
		sm_port_release_changes(portp);
	}
}

// -------------------------------------------------------------------------- //


/*
 * Build SM Service Record
 */
static	void
buildServiceRecordSM(STL_SERVICE_RECORD * srp, uint8_t * servName, uint64_t servID,
					 uint64_t gid_prefix, uint64_t guid, uint16_t flags, uint32_t lease,
					 uint8_t smVersion, uint8_t smState, uint32_t smCapability)
{

	srp->RID.ServiceID = servID;
	srp->RID.ServiceGID.Type.Global.SubnetPrefix = gid_prefix;
	srp->RID.ServiceGID.Type.Global.InterfaceID = guid;
	srp->ServiceLease = lease;
	strncpy((void *) srp->ServiceName, (void *) servName, sizeof(srp->ServiceName));
	srp->ServiceData16[0] = flags;
	srp->RID.Reserved = 0;
	srp->Reserved = 0;

	// encode SM version and state into first bytes of data8
	srp->ServiceData8[0] = smVersion;
	srp->ServiceData8[1] = smState;

	// encode SM capability bits into data32[3]
	srp->ServiceData32[3] = smCapability;

	// add checksums to first 3 words of data32 and the consistency check levels to 
	// the bytes 2 and 3 of data8 if we are configured to do so
	srp->ServiceData32[0] = sm_config.consistency_checksum;
	srp->ServiceData32[1] = pm_config.consistency_checksum;
	(void)vs_rdlock(&old_topology_lock);
	VirtualFabrics_t *VirtualFabrics = old_topology.vfs_ptr;
	if (VirtualFabrics)
		srp->ServiceData32[2] = VirtualFabrics->consistency_checksum;
	else
		srp->ServiceData32[2] = 0;
	(void)vs_rwunlock(&old_topology_lock);
	srp->ServiceData8[2] = sm_config.config_consistency_check_level;
	srp->ServiceData8[3] = pm_config.config_consistency_check_level;
	// supply the current XM checksum version
	srp->ServiceData8[4] = FM_PROTOCOL_VERSION;

}// End of buildServiceRecordSM()

static
	Status_t
addServiceRecordSM(void)
{
	uint16_t flags;
	uint64_t lease;
	uint64_t time_now;
	STL_SERVICE_RECORD sr;
	ServiceRecKey_t *srkeyp;
	OpaServiceRecord_t *osrp;

	IB_ENTER(__func__, 0, 0, 0, 0);

	// Build master SM service record
	memset((void *) &sr, 0, sizeof(STL_SERVICE_RECORD));
	flags = sm_config.priority;
	lease = 0xFFFFFFFF;
	buildServiceRecordSM(&sr, (void *) SM_SERVICE_NAME, SM_SERVICE_ID,
						 sm_config.subnet_prefix, sm_smInfo.PortGUID, flags, lease,
						 SM_VERSION, SM_STATE_MASTER, SM_CAPABILITY_VSWINFO);

	// Allocate and build service record key
	srkeyp = (ServiceRecKey_t *) malloc(sizeof(ServiceRecKey_t));
	if (srkeyp == NULL) {
		IB_FATAL_ERROR_NODUMP("addServiceRecordSM: Can't allocate service record key");
		IB_EXIT(__func__, VSTATUS_NOMEM);
		return VSTATUS_NOMEM;
	}
	srkeyp->serviceId = sr.RID.ServiceID;
	memcpy(&srkeyp->serviceGid, &sr.RID.ServiceGID, sizeof(IB_GID));
	srkeyp->servicep_key = sr.RID.ServiceP_Key;

	// Lock service record table
	if (vs_lock(&saServiceRecords.serviceRecLock) != VSTATUS_OK) {
		free(srkeyp);
		return VSTATUS_NOMEM;
	}
	// Allocate and add SM service record
	if (!((osrp = (OpaServiceRecord_t *) malloc(sizeof(OpaServiceRecord_t))))) {
		free(srkeyp);
		(void) vs_unlock(&saServiceRecords.serviceRecLock);
		IB_FATAL_ERROR_NODUMP("addServiceRecordSM: Can't allocate Service Record hash entry");
		IB_EXIT(__func__, VSTATUS_NOMEM);
		return VSTATUS_NOMEM;
	}
	osrp->serviceRecord = sr;
	osrp->pkeyDefined = 0;
	(void) vs_time_get(&time_now);
	if (sr.ServiceLease != 0xFFFFFFFF)
		osrp->expireTime = time_now + ((uint64_t) sr.ServiceLease * 1000000);
	else
		osrp->expireTime = VTIMER_ETERNITY;

	if (!cs_hashtable_insert(saServiceRecords.serviceRecMap, srkeyp, osrp)) {
		(void) vs_unlock(&saServiceRecords.serviceRecLock);
		free(srkeyp);
		free(osrp);
		IB_LOG_ERROR_FMT(__func__,
						 "Failed to ADD serviced record ID=" FMT_U64
						 ", serviceName[%s] to service record hashtable", sr.RID.ServiceID,
						 sr.ServiceName);
		IB_EXIT(__func__, VSTATUS_BAD);
		return VSTATUS_BAD;
	}
	// Unlock service record hash table
	(void) vs_unlock(&saServiceRecords.serviceRecLock);

	return VSTATUS_OK;

}								// End of addServiceRecordSM()

Status_t
sm_transition(uint32_t new_state)
{
	Status_t status;
	uint32_t old_state = sm_state;

	IB_ENTER(__func__, new_state, 0, 0, 0);

//
//  Assume failure.
//
	status = VSTATUS_BAD;

//
//  Check the validity of the transition.
//
	if (sm_state == new_state) {
		/* no transition to do, already there */
		IB_LOG_INFO("No transition necessary ", new_state);
		sm_smInfo.u.s.SMStateCurrent = sm_state;
		IB_EXIT(__func__, VSTATUS_OK);
		return (VSTATUS_OK);
	}

	switch (sm_state) {
	case SM_STATE_NOTACTIVE:
		if (new_state == SM_STATE_DISCOVERING || new_state == SM_STATE_STANDBY) {
			sm_state = new_state;
			status = VSTATUS_OK;
		}
		break;
	case SM_STATE_DISCOVERING:
		if ((new_state == SM_STATE_STANDBY) || (new_state == SM_STATE_MASTER)
			|| (new_state == SM_STATE_NOTACTIVE))
		{
			sm_state = new_state;
			status = VSTATUS_OK;
		}
		break;
	case SM_STATE_STANDBY:
		if ((new_state == SM_STATE_MASTER) || (new_state == SM_STATE_DISCOVERING)
			|| (new_state == SM_STATE_NOTACTIVE))
		{
			sm_state = new_state;
			status = VSTATUS_OK;
		}
		break;
	case SM_STATE_MASTER:
		if ((new_state == SM_STATE_STANDBY) || (new_state == SM_STATE_NOTACTIVE)
			|| (new_state == SM_STATE_DISCOVERING))
		{
			sm_state = new_state;
			status = VSTATUS_OK;
			// if we're transitioning away from master, restore the priority
			sm_restorePriorityOnly();
		}
		break;
	default:
		break;
	}

	if (new_state == SM_STATE_MASTER) {

		(void)vs_rdlock(&old_topology_lock);
		VirtualFabrics_t *VirtualFabrics = old_topology.vfs_ptr;
		if (VirtualFabrics) {
			(void)vs_rwunlock(&old_topology_lock);
			sa_SetDefBcGrp();
		}
		else
			(void)vs_rwunlock(&old_topology_lock);
	}
//
//  Reflect the state in the SMInfo struct.
//
	if (status == VSTATUS_OK) {
		switch (sm_state) {
		case SM_STATE_NOTACTIVE:
			INCREMENT_COUNTER(smCounterSmStateToInactive);
			break;
		case SM_STATE_DISCOVERING:
			INCREMENT_COUNTER(smCounterSmStateToDiscovering);
			break;
		case SM_STATE_STANDBY:
			INCREMENT_COUNTER(smCounterSmStateToStandby);
			break;
		case SM_STATE_MASTER:
			INCREMENT_COUNTER(smCounterSmStateToMaster);
			(void) addServiceRecordSM();
			sm_masterStartTime = (uint32_t)time(NULL);
			break;
		default:
			break;
		}

		if (new_state == SM_STATE_STANDBY)
			smCsmLogMessage(CSM_SEV_NOTICE, CSM_COND_SM_STATE_TO_STANDBY, getMyCsmNodeId(),
							NULL, "transition from %s to %s", sm_getStateText(old_state),
							sm_getStateText(new_state));
		else if (new_state == SM_STATE_MASTER)
			smCsmLogMessage(CSM_SEV_NOTICE, CSM_COND_SM_STATE_TO_MASTER, getMyCsmNodeId(), NULL,
							"transition from %s to %s", sm_getStateText(old_state),
							sm_getStateText(new_state));
		else if (new_state == SM_STATE_NOTACTIVE)
			smCsmLogMessage(CSM_SEV_NOTICE, CSM_COND_SM_STATE_TO_NOTACTIVE, getMyCsmNodeId(),
							NULL, "transition from %s to %s", sm_getStateText(old_state),
							sm_getStateText(new_state));
		else
			IB_LOG_INFINI_INFO_FMT(__func__, "SM STATE TRANSITION from %s to %s",
								   sm_getStateText(old_state), sm_getStateText(new_state));

		sm_smInfo.u.s.SMStateCurrent = sm_state;
		sm_prevState = old_state;
		(void) sm_dbsync_updateSm(sm_smInfo.PortGUID, &sm_smInfo);
#ifdef __VXWORKS__
		/* set SM state in IDB */
		(void) idbSetSmState(sm_state);
#endif
	} else {
		IB_LOG_ERROR_FMT(__func__, "SM illegal STATE TRANSITION from %s to %s",
						 sm_getStateText(old_state), sm_getStateText(new_state));
	}

	IB_EXIT(__func__, status);
	return (status);
}

void
sm_elevatePriority(void)
{
	// Do not elevate priority if we have never seen another SM
	// This way, if the preferred secondary boots first, the preferred
	// master can take over.
	// Note, we never become master if our port is down, so we don't need to
	// worry about port state
	if (sm_saw_another_sm && sm_config.elevated_priority > sm_config.priority) {
		sm_smInfo.u.s.Priority = sm_config.elevated_priority;
		(void) sm_dbsync_updateSm(sm_smInfo.PortGUID, &sm_smInfo);
	}
}

void
sm_restorePriorityOnly(void)
{
	// undo elevated priority
	sm_smInfo.u.s.Priority = sm_config.priority;
	(void) sm_dbsync_updateSm(sm_smInfo.PortGUID, &sm_smInfo);
	if (sm_state == SM_STATE_MASTER)
		sm_forceSweep("SM Priority Restored");
}

// undo priority and reset negotiation
void
sm_restorePriority(void)
{
	sm_saw_another_sm = FALSE;
	sm_restorePriorityOnly();
}

// -------------------------------------------------------------------------- //

Status_t
sm_error(Status_t status)
{
	int8_t *cause;

	IB_ENTER(__func__, status, 0, 0, 0);

	if (sm_debug != 0) {
		switch (status) {
		case VSTATUS_OK:
			cause = (int8_t *) "good status";
			break;
		case VSTATUS_BAD:
			cause = (int8_t *) "bad status";
			break;
		case VSTATUS_AGAIN:
			cause = (int8_t *) "retry";
			break;
		case VSTATUS_CONDITIONAL:
			cause = (int8_t *) "mkey compare failed";
			break;
		case VSTATUS_DROP:
			cause = (int8_t *) "drop this MAD";
			break;
		case VSTATUS_EIO:
			cause = (int8_t *) "EIO";
			break;
		case VSTATUS_EXPIRED:
			cause = (int8_t *) "timer expired";
			break;
		case VSTATUS_FORWARD:
			cause = (int8_t *) "forward this MAD";
			break;
		case VSTATUS_NOT_MASTER:
			cause = (int8_t *) "not the MASTER";
			break;
		case VSTATUS_QEMPTY:
			cause = (int8_t *) "out of records";
			break;
		case VSTATUS_TIMEOUT:
			cause = (int8_t *) "timeout";
			break;
		default:
			cause = (int8_t *) "unknown error";
			break;
		}

		printf("SM : %s\n", cause);
	}

	IB_EXIT(__func__, VSTATUS_OK);
	return (VSTATUS_OK);
}

// -------------------------------------------------------------------------- //

Status_t
sm_start_thread(SMThread_t * smthreadp)
{
	Status_t status;

	IB_ENTER(__func__, smthreadp, 0, 0, 0);

	if (sm_debug != 0) {
		printf("Starting %s\n", smthreadp->id);
	}
//
//  Sleep for half a second to let the previous thread startup.
//
	(void) vs_thread_sleep(VTIMER_1S / 2);

//
//  Start the thread.
//
	status = vs_thread_create(&smthreadp->handle,
							  (unsigned char *) smthreadp->id,
							  smthreadp->function, 0, NULL, SM_STACK_SIZE);

	IB_EXIT(__func__, status);
	return (status);
}

// -------------------------------------------------------------------------- //

// JSY #undef   IB_LOG_INFO
// JSY #define  IB_LOG_INFO(A,B)    printf(A)

Status_t
sm_dump_mai(const char *header, Mai_t * maip)
{
	int i;
	uint8_t *cp;
	MaiAddrInfo_t *addrInfop;
	Mad_t *madp;

	if (!IB_LOG_IS_INTERESTED(VS_LOG_INFO))
		return VSTATUS_OK;

	IB_ENTER(__func__, maip, 0, 0, 0);

	IB_LOG_INFO0(header);

	addrInfop = &maip->addrInfo;
	IB_LOG_INFO_FMT(__func__, "AddrInfo:\tSLID=%08x   DLID=%08x  SL=%u\n",
					addrInfop->slid, addrInfop->dlid, addrInfop->sl);
	IB_LOG_INFO_FMT(__func__, "         \tPKEY=%04x   SRC_QP=%u    DST_QP=%u",
					addrInfop->pkey, addrInfop->srcqp, addrInfop->destqp);
	IB_LOG_INFO_FMT(__func__, "         \tQKEY=%08x",
					addrInfop->qkey);

	madp = &maip->base;
	IB_LOG_INFO_FMT(__func__, "Mad:\tBVERSION=%d   CVERSION=%d", madp->bversion, madp->cversion);
	IB_LOG_INFO_FMT(__func__, "\tMCLASS=%x   METHOD=%x   STATUS=%x",
					madp->mclass, madp->method, madp->status);
	IB_LOG_INFO_FMT(__func__, "\tHOP_POINTER=%d   HOP_COUNT=%d", madp->hopPointer, madp->hopCount);
	IB_LOG_INFO_FMT(__func__, "\tTID=" FMT_U64 "   AID=%04x   AMOD=%08x",
					madp->tid, madp->aid, (int) madp->amod);

	if (madp->bversion == STL_BASE_VERSION) {
		DRStlSmp_t drStlSmp;
		BSWAPCOPY_STL_DR_SMP((DRStlSmp_t *) & (maip->data), &drStlSmp);
		IB_LOG_INFO_FMT(__func__, "\tMKEY=" FMT_U64 "", drStlSmp.M_Key);

		cp = drStlSmp.SMPData;
		IB_LOG_INFO0("DATA:");
		for (i = 0; i < 4; i++, cp += 16) {
			IB_LOG_INFO_FMT(__func__, "\t%02x %02x %02x %02x %02x %02x %02x %02x"
							" %02x %02x %02x %02x %02x %02x %02x %02x",
							*(cp + 0), *(cp + 1), *(cp + 2), *(cp + 3), *(cp + 4),
							*(cp + 5), *(cp + 6), *(cp + 7), *(cp + 8), *(cp + 9),
							*(cp + 10), *(cp + 11), *(cp + 12), *(cp + 13), *(cp + 14),
							*(cp + 15));
		}

		// Ipath
		cp = drStlSmp.InitPath;
		IB_LOG_INFO0("IPATH:");
		for (i = 0; i < 4; i++, cp += 16) {
			IB_LOG_INFO_FMT(__func__, "\t%02x %02x %02x %02x %02x %02x %02x %02x"
							" %02x %02x %02x %02x %02x %02x %02x %02x",
							*(cp + 0), *(cp + 1), *(cp + 2), *(cp + 3), *(cp + 4),
							*(cp + 5), *(cp + 6), *(cp + 7), *(cp + 8), *(cp + 9),
							*(cp + 10), *(cp + 11), *(cp + 12), *(cp + 13), *(cp + 14),
							*(cp + 15));
		}

		// Rpath
		cp = drStlSmp.RetPath;
		IB_LOG_INFO0("RPATH:");
		for (i = 0; i < 4; i++, cp += 16) {
			IB_LOG_INFO_FMT(__func__, "\t%02x %02x %02x %02x %02x %02x %02x %02x"
							" %02x %02x %02x %02x %02x %02x %02x %02x",
							*(cp + 0), *(cp + 1), *(cp + 2), *(cp + 3), *(cp + 4),
							*(cp + 5), *(cp + 6), *(cp + 7), *(cp + 8), *(cp + 9),
							*(cp + 10), *(cp + 11), *(cp + 12), *(cp + 13), *(cp + 14),
							*(cp + 15));
		}
	}

	IB_LOG_INFO0("============================================================");

	IB_EXIT(__func__, VSTATUS_OK);
	return (VSTATUS_OK);
}

//---------------------------------------------------------------------------//

void
sm_util_print_search_stats(void)
{

	sysPrintf("Node Guid: %u\n", (int) sm_node_guid_cnt);
	sysPrintf("Node ID  : %u\n", (int) sm_node_id_cnt);
	sysPrintf("Port Guid: %u\n", (int) sm_port_guid_cnt);
	sysPrintf("Port ID  : %u\n", (int) sm_port_id_cnt);
	sysPrintf("NP   ID  : %u\n", (int) sm_np_id_cnt);
	sysPrintf("Port Lid : %u\n", (int) sm_port_lid_cnt);
	sysPrintf("NP   Lid : %u\n", (int) sm_np_lid_cnt);
	sysPrintf("Switch ID: %u\n", (int) sm_switch_id_cnt);
	sysPrintf("Port Node: %u\n", (int) sm_port_node_cnt);

}

/*
 * Is this a master SM with a valid searchable topology
*/
uint32_t
sm_util_isTopologyValid()
{
	/* return true if master and valid searchable topology DB */
	if (sm_util_get_state() == SM_STATE_MASTER && sm_util_get_passcount())
		return 1;
	else
		return 0;
}


uint32_t
sm_util_get_passcount(void)
{
	return topology_passcount;
}


uint32_t
sm_util_get_state(void)
{
	return sm_state;
}


void
sm_util_set_non_resp(uint32_t sec, uint32_t max_count)
{
	sm_config.non_resp_tsec = sec;
	sm_config.non_resp_max_count = max_count;
}

void
sm_util_print_non_resp_config(void)
{
	sysPrintf("Timeout: %" CS64 "ull Count: %u\n", sm_config.non_resp_tsec,
			  (int) sm_config.non_resp_max_count);
}

#if defined(__VXWORKS__)
Port_t *
sm_get_port(const Node_t * nodep, uint32_t portIndex)
{
	if (portIndex > nodep->nodeInfo.NumPorts) {
		IB_LOG_ERROR("Invalid node port record index, index=", portIndex);
	} else {
		return &nodep->port[portIndex];
	}

	return NULL;
}
#endif

static Status_t
sm_util_alloc_port(Port_t * portp, int numPorts)
{
	Status_t status;

	if (smDebugDynamicPortAlloc)
		IB_ENTER(__func__, 0, 0, 0, 0);

	// Allocate port record associated with the port.
	status = vs_pool_alloc(&sm_pool, sizeof(PortData_t), (void *) &portp->portData);
	if (status != VSTATUS_OK) {
		IB_LOG_ERROR0("can't malloc port");
		(void) vs_pool_free(&sm_pool, (void *) portp->portData);
		portp->portData = NULL;
		if (smDebugDynamicPortAlloc)
			IB_EXIT(__func__, status);
		return (status);
	}
	// Initialize port record.
	memset(portp->portData, 0, sizeof(PortData_t));

	if (!bitset_init(&sm_pool, &portp->portData->vfMember, MAX_VFABRICS)) {
		status = VSTATUS_BAD;
		IB_LOG_ERROR0("can't malloc port data");
		(void) vs_pool_free(&sm_pool, (void *) portp->portData);
		portp->portData = NULL;
		if (smDebugDynamicPortAlloc)
			IB_EXIT(__func__, status);
		return (status);
	}

	if (!bitset_init(&sm_pool, &portp->portData->qosMember, MAX_QOS_GROUPS)) {
		status = VSTATUS_BAD;
		IB_LOG_ERROR0("can't malloc port data");
		bitset_free(&portp->portData->vfMember);
		(void) vs_pool_free(&sm_pool, (void *) portp->portData);
		portp->portData = NULL;
		if (smDebugDynamicPortAlloc)
			IB_EXIT(__func__, status);
		return (status);
	}

	if (!bitset_init(&sm_pool, &portp->portData->fullPKeyMember, MAX_VFABRICS)) {
		status = VSTATUS_BAD;
		IB_LOG_ERROR0("can't malloc port data");
		bitset_free(&portp->portData->vfMember);
		bitset_free(&portp->portData->qosMember);
		(void) vs_pool_free(&sm_pool, (void *) portp->portData);
		portp->portData = NULL;
		if (smDebugDynamicPortAlloc)
			IB_EXIT(__func__, status);
		return (status);
	}
	if (!bitset_init(&sm_pool, &portp->portData->pkey_idxs, SM_PKEYS)) {
		status = VSTATUS_BAD;
		IB_LOG_ERROR0("can't malloc port data");
		bitset_free(&portp->portData->vfMember);
		bitset_free(&portp->portData->qosMember);
		bitset_free(&portp->portData->fullPKeyMember);
		(void) vs_pool_free(&sm_pool, (void *) portp->portData);
		portp->portData = NULL;
		if (smDebugDynamicPortAlloc)
		IB_EXIT(__func__, status);
		return (status);
	}

	if (!bitset_init(&sm_pool, &portp->portData->dgMember, MAX_VFABRIC_GROUPS)) {
		status = VSTATUS_BAD;
		IB_LOG_ERROR0("can't malloc port data");
		bitset_free(&portp->portData->vfMember);
		bitset_free(&portp->portData->qosMember);
		bitset_free(&portp->portData->fullPKeyMember);
		bitset_free(&portp->portData->pkey_idxs);
		(void) vs_pool_free(&sm_pool, (void *) portp->portData);
		portp->portData = NULL;
		if (smDebugDynamicPortAlloc)
			IB_EXIT(__func__, status);
		return (status);
	}

	if (smDebugDynamicPortAlloc)
		IB_EXIT(__func__, VSTATUS_OK);

	return VSTATUS_OK;
}

PortData_t *
sm_alloc_port(Topology_t * topop, Node_t * nodep, uint32_t portIndex)
{
	if (smDebugDynamicPortAlloc)
		IB_ENTER(__func__, 0, 0, 0, 0);

	if (nodep->port[portIndex].portData == NULL) {

		if (smDebugDynamicPortAlloc) {
			IB_LOG_INFINI_INFO_FMT(__func__, "Allocating port %d for node %d",
								   portIndex, nodep->index);
		}
		// Allocate port record associated with the port.
		if (sm_util_alloc_port(&nodep->port[portIndex], nodep->nodeInfo.NumPorts) !=
			VSTATUS_OK) {
			return NULL;
		}
		// Assign the node parent ptr to improve search performance.
		nodep->port[portIndex].portData->nodePtr = nodep;
	}

	if (smDebugDynamicPortAlloc)
		IB_EXIT(__func__, VSTATUS_OK);

	return nodep->port[portIndex].portData;
}

static void
sm_util_free_port(Port_t * portp)
{
	if (smDebugDynamicPortAlloc)
		IB_ENTER(__func__, 0, 0, 0, 0);

	// Undo the allocations done by sm_util_alloc_port
	bitset_free(&portp->portData->vportOnlyVfMember);
	bitset_free(&portp->portData->vportOnlyFullMember);
	if (portp->portData->vports) {
		cl_map_item_t *item;
		uint32_t v;

		for (v = 0; v < portp->portData->numVPorts; ++v) {
			bitset_free(&portp->portData->vports[v].vfMember);
			bitset_free(&portp->portData->vports[v].fullPKeyMember);
		}
		for (item = cl_qmap_head(&portp->portData->vnodeMap);
			item != cl_qmap_end(&portp->portData->vnodeMap); ) {
			cl_map_item_t *next = cl_qmap_next(item);
			VNode_t *vnodep = (VNode_t *)cl_qmap_obj((cl_map_obj_t *)item);

			cl_qmap_remove_item(&portp->portData->vnodeMap, item);
			vs_pool_free(&sm_pool, vnodep);
			item = next;
		}
		vs_pool_free(&sm_pool, portp->portData->vports);
		portp->portData->vports = NULL;
	}
	bitset_free(&portp->portData->vfMember);
	bitset_free(&portp->portData->qosMember);
	bitset_free(&portp->portData->fullPKeyMember);
	bitset_free(&portp->portData->dgMember);
	bitset_free(&portp->portData->pkey_idxs);
	(void) vs_pool_free(&sm_pool, (void *) portp->portData);
	portp->portData = NULL;

	if (smDebugDynamicPortAlloc)
		IB_EXIT(__func__, VSTATUS_OK);
}

void
sm_free_port(Topology_t * topop, Port_t * portp)
{
	if (smDebugDynamicPortAlloc)
		IB_ENTER(__func__, 0, 0, 0, 0);

	if (sm_valid_port(portp)) {
		if (smDebugDynamicPortAlloc) {
			IB_LOG_INFINI_INFO_FMT(__func__, "Freeing  port %d"FMT_PN" for node %d",
								   portp->index, sm_GetLogPortName(portp),
								   ((Node_t *) portp->portData->nodePtr)->index);
		}

		if (topop->portMap)
			cl_qmap_remove(topop->portMap, portp->portData->guid);
		stl_sm_cca_hfi_ref_release(&portp->portData->congConRefCount);
		LIST_ITEM *p;
		int i;
		for (i=0; i<2; i++) {
			while (!QListIsEmpty(&portp->portData->scscMapInfo.scscMapList[i])) {
				p = QListTail(&portp->portData->scscMapInfo.scscMapList[i]);
				PortDataSCSCMapPortMask *pscsc = (PortDataSCSCMapPortMask *)QListObj(p);
				QListRemoveTail(&portp->portData->scscMapInfo.scscMapList[i]);
				vs_pool_free(&sm_pool, pscsc->SCSCMap);
				pscsc->SCSCMap = NULL;
				vs_pool_free(&sm_pool, pscsc);
			}
			QListDestroy(&portp->portData->scscMapInfo.scscMapList[i]);
		}

		while (!QListIsEmpty(&portp->portData->sitScVltMapInfo.sitScVltMapList)) {
			p = QListTail(&portp->portData->sitScVltMapInfo.sitScVltMapList);
			PortDataSitSCVLTMapPortMask *pSitScVltMap = (PortDataSitSCVLTMapPortMask *)QListObj(p);
			QListRemoveTail(&portp->portData->sitScVltMapInfo.sitScVltMapList);
			vs_pool_free(&sm_pool, pSitScVltMap->SitSCVLTMap);
			pSitScVltMap->SitSCVLTMap = NULL;
			vs_pool_free(&sm_pool, pSitScVltMap);
		}
		QListDestroy(&portp->portData->sitScVltMapInfo.sitScVltMapList);

		sm_port_releaseNewArb(portp);

		sm_util_free_port(portp);
	}

	if (smDebugDynamicPortAlloc)
		IB_EXIT(__func__, VSTATUS_OK);
}

void
sm_node_free_port(Topology_t * topop, Node_t * nodep)
{
	Port_t * portp;

	if (!nodep) return;

	for_all_ports(nodep, portp)
		sm_free_port(topop, portp);
}

Status_t
sm_build_node_array(Topology_t * topop)
{
	Status_t status;
	int i;
	Node_t *nodep;

	status =
		vs_pool_alloc(&sm_pool, sizeof(Node_t *) * topop->num_nodes,
					  (void *) &topop->nodeArray);
	if (status != VSTATUS_OK) {
		IB_LOG_WARN("failed to allocate node array", status);
		return status;
	}

	status = VSTATUS_OK;
	for (i = 0, nodep = topop->node_head; nodep != NULL; ++i, nodep = nodep->next) {
		if (i >= topop->num_nodes) {
			IB_LOG_WARN("found more nodes in node list than expected", 0);
			status = VSTATUS_BAD;
			break;
		} else if (nodep->index >= topop->num_nodes) {
			IB_LOG_WARN("found node with invalid index; skipping",
						nodep->index);
		} else {
			topop->nodeArray[nodep->index] = nodep;
		}
	}

	return status;
}

//---------------------------------------------------------------------------//

void
sm_setTrapThreshold(uint32_t trapThreshold, uint32_t min_trap_count)
{
	sm_trapThreshold = trapThreshold;
	sm_trapThreshold_minCount = min_trap_count;
	if (sm_trapThreshold == 0) {
		sm_trapThresholdWindow = 0;
	} else {
		sm_trapThresholdWindow =
			(60ull * VTIMER_1S * sm_trapThreshold_minCount) / sm_trapThreshold;
	}
}

//---------------------------------------------------------------------------//
//
// Methods for interacting generically with "removed" fabric entities.
//

void
sm_removedEntities_init(void)
{
	Status_t status = VSTATUS_OK;

	IB_ENTER(__func__, 0, 0, 0, 0);

	if (sm_removedEntities.initialized) {
		IB_LOG_VERBOSE0("already initialized!");
		return;
	}

	cl_qmap_init(&sm_removedEntities.nodeMap, NULL);

	status = vs_lock_init(&sm_removedEntities.lock, VLOCK_FREE, VLOCK_THREAD);
	if (status != VSTATUS_OK) {
		IB_FATAL_ERROR_NODUMP("sm_removedEntities_init: failed to initialize lock");
	}

	sm_removedEntities.initialized = 1;

	IB_EXIT(__func__, 0);
	return;
}

void
sm_removedEntities_destroy(void)
{
	(void) vs_lock_delete(&sm_removedEntities.lock);
	sm_removedEntities.initialized = 0;
}

static void
sm_removedEntities_freePort(RemovedPort_t * rp)
{
	(void) vs_pool_free(&sm_pool, rp);
}

static Status_t
sm_removedEntities_addNode(RemovedNode_t * rn)
{
	if (cl_qmap_insert(&sm_removedEntities.nodeMap, rn->guid, &rn->mapObj.item) !=
		&rn->mapObj.item)
		return VSTATUS_BAD;

	cl_qmap_set_obj(&rn->mapObj, rn);
	return VSTATUS_OK;
}

static Status_t
sm_removedEntities_addPortToNode(RemovedNode_t * rn, RemovedPort_t * rp)
{
	RemovedPort_t *prev = NULL, *curr = rn->ports;

	while (curr != NULL && curr->index < rp->index) {
		prev = curr;
		curr = curr->next;
	}

	// duplicate?
	if (curr != NULL && curr->index == rp->index)
		return VSTATUS_BAD;

	rp->next = curr;

	if (prev != NULL)
		prev->next = rp;
	else
		rn->ports = rp;

	return VSTATUS_OK;
}

static RemovedNode_t *
sm_removedEntities_findNodeByGuid(uint64_t guid)
{
	cl_map_item_t *mi;

	// find node; create if necessary
	mi = cl_qmap_get(&sm_removedEntities.nodeMap, guid);
	if (mi == cl_qmap_end(&sm_removedEntities.nodeMap))
		return NULL;

	return (RemovedNode_t *) cl_qmap_obj((const cl_map_obj_t * const) mi);
}

static RemovedPort_t *
sm_removedEntities_findPortByIndex(RemovedNode_t * rn, uint8_t index)
{
	RemovedPort_t *rp;

	if (rn == NULL)
		return NULL;

	rp = rn->ports;
	while (rp != NULL && rp->index != index)
		rp = rp->next;

	return rp;
}

static RemovedPort_t *
sm_removedEntities_removePortByIndex(RemovedNode_t * rn, uint8_t index)
{
	RemovedPort_t *prev = NULL, *curr = NULL;

	if (rn == NULL)
		return NULL;

	curr = rn->ports;
	while (curr != NULL && curr->index < index) {
		prev = curr;
		curr = curr->next;
	}

	if (curr == NULL || curr->index != index)
		return NULL;

	if (prev != NULL)
		prev->next = curr->next;
	else
		rn->ports = curr->next;

	return curr;
}

static Status_t
sm_removedEntities_removeNode(RemovedNode_t * rn, void (*clean) (RemovedPort_t *))
{
	RemovedPort_t *rp;
	cl_map_item_t *mi;

	mi = cl_qmap_get(&sm_removedEntities.nodeMap, rn->guid);
	if (mi == cl_qmap_end(&sm_removedEntities.nodeMap)) {
		return VSTATUS_BAD;
	}

	while (rn->ports != NULL) {
		rp = sm_removedEntities_removePortByIndex(rn, rn->ports->index);
		if (rp != NULL && clean != NULL)
			clean(rp);
	}

	cl_qmap_remove_item(&sm_removedEntities.nodeMap, mi);

	return VSTATUS_OK;
}

static void
sm_removedEntities_reasonToString(RemovedEntityReason_t reason, char *str, int len)
{
	switch (reason) {
	case SM_REMOVAL_REASON_1X_LINK:
		strncpy(str, "1x Link Width", MIN(14, len));
		break;
	case SM_REMOVAL_REASON_TRAP_SUPPRESS:
		strncpy(str, "Trap Threshold Exceeded", MIN(24, len));
		break;
	case SM_REMOVAL_REASON_MC_DOS:
		strncpy(str, "Mcast DOS Threshold Exceeded", MIN(32, len));
		break;
	default:
		strncpy(str, "Unknown", MIN(8, len));
		break;
	}
}

Status_t
sm_removedEntities_reportPort(Node_t * nodep, Port_t * portp, RemovedEntityReason_t reason)
{
	Status_t status;
	RemovedNode_t *rn;
	RemovedPort_t *rp;
	uint8_t newNode = 0;

	IB_ENTER(__func__, nodep, portp, 0, 0);

	if (nodep == NULL || !sm_valid_port(portp)) {
		IB_LOG_ERROR0("invalid node or port specified");
		IB_EXIT(__func__, VSTATUS_ILLPARM);
		return VSTATUS_ILLPARM;
	}

	(void) vs_lock(&sm_removedEntities.lock);

	rn = sm_removedEntities_findNodeByGuid(nodep->nodeInfo.NodeGUID);
	if (rn == NULL) {
		status = vs_pool_alloc(&sm_pool, sizeof(RemovedNode_t), (void *) &rn);
		if (status != VSTATUS_OK) {
			(void) vs_unlock(&sm_removedEntities.lock);
			IB_LOG_WARN_FMT(__func__,
							"Failed to allocate memory to store node info: Node='%s', GUID="
							FMT_U64 ", NodeIndex=%d, PortIndex=%d"FMT_PN, sm_nodeDescString(nodep),
							nodep->nodeInfo.NodeGUID, nodep->index, portp->index, sm_GetLogPortName(portp));
			IB_EXIT(__func__, status);
			return status;
		}
		rn->guid = nodep->nodeInfo.NodeGUID;
		rn->desc = nodep->nodeDesc;
		rn->ports = NULL;
		newNode = 1;
	}

	if (!newNode) {
		// node already exists; does the port?
		rp = sm_removedEntities_findPortByIndex(rn, portp->index);
		if (rp != NULL) {
			// tried to mark a port that's already been marked; warn somebody
			(void) vs_unlock(&sm_removedEntities.lock);
			IB_LOG_WARN_FMT(__func__,
							"Failed to add port to node (already exists): Node='%s', GUID="
							FMT_U64 ", NodeIndex=%d, PortIndex=%d"FMT_PN, sm_nodeDescString(nodep),
							nodep->nodeInfo.NodeGUID, nodep->index, portp->index, sm_GetLogPortName(portp));
			IB_EXIT(__func__, VSTATUS_BAD);
			return VSTATUS_BAD;
		}
	}
	// create port
	status = vs_pool_alloc(&sm_pool, sizeof(RemovedPort_t), (void *) &rp);
	if (status != VSTATUS_OK) {
		(void) vs_unlock(&sm_removedEntities.lock);
		IB_LOG_WARN_FMT(__func__,
						"Failed to allocate memory to store port info: Node='%s', GUID=" FMT_U64
						", NodeIndex=%d, PortIndex=%d"FMT_PN, sm_nodeDescString(nodep),
						nodep->nodeInfo.NodeGUID, nodep->index, portp->index, sm_GetLogPortName(portp));
		if (newNode)
			(void) vs_pool_free(&sm_pool, rn);
		IB_EXIT(__func__, status);
		return status;
	}

	rp->guid = portp->portData->guid;
	rp->index = portp->index;
	rp->reason = reason;

	// connect node and port
	status = sm_removedEntities_addPortToNode(rn, rp);
	if (status != VSTATUS_OK) {
		(void) vs_unlock(&sm_removedEntities.lock);
		IB_LOG_WARN_FMT(__func__,
						"Failed to add port to node: Node='%s', GUID=" FMT_U64
						", NodeIndex=%d, PortIndex=%d"FMT_PN, sm_nodeDescString(nodep),
						nodep->nodeInfo.NodeGUID, nodep->index, portp->index, sm_GetLogPortName(portp));
		if (newNode)
			(void) vs_pool_free(&sm_pool, rn);
		(void) vs_pool_free(&sm_pool, rp);
		IB_EXIT(__func__, VSTATUS_BAD);
		return VSTATUS_BAD;
	}
	// add port if node entry was just created
	if (newNode && sm_removedEntities_addNode(rn) != VSTATUS_OK) {
		(void) vs_unlock(&sm_removedEntities.lock);
		IB_LOG_WARN_FMT(__func__,
						"Failed to add node to map (already exists): Node='%s', GUID=" FMT_U64
						", NodeIndex=%d, PortIndex=%d"FMT_PN, sm_nodeDescString(nodep),
						nodep->nodeInfo.NodeGUID, nodep->index, portp->index, sm_GetLogPortName(portp));
		(void) vs_pool_free(&sm_pool, rn);
		(void) vs_pool_free(&sm_pool, rp);
		IB_EXIT(__func__, VSTATUS_BAD);
		return VSTATUS_BAD;
	}

	(void) vs_unlock(&sm_removedEntities.lock);

	IB_EXIT(__func__, VSTATUS_OK);
	return VSTATUS_OK;
}

Status_t
sm_removedEntities_clearNode(Node_t * nodep)
{
	RemovedNode_t *rn;

	IB_ENTER(__func__, nodep, 0, 0, 0);

	(void) vs_lock(&sm_removedEntities.lock);

	rn = sm_removedEntities_findNodeByGuid(nodep->nodeInfo.NodeGUID);
	if (rn == NULL) {
		(void) vs_unlock(&sm_removedEntities.lock);
		return VSTATUS_BAD;
	}

	sm_removedEntities_removeNode(rn, sm_removedEntities_freePort);
	(void) vs_pool_free(&sm_pool, rn);

	(void) vs_unlock(&sm_removedEntities.lock);

	IB_EXIT(__func__, VSTATUS_OK);
	return VSTATUS_OK;
}

Status_t
sm_removedEntities_clearPort(Node_t * nodep, Port_t * portp)
{
	RemovedNode_t *rn;
	RemovedPort_t *rp;

	IB_ENTER(__func__, nodep, portp, 0, 0);

	(void) vs_lock(&sm_removedEntities.lock);

	rn = sm_removedEntities_findNodeByGuid(nodep->nodeInfo.NodeGUID);
	if (rn == NULL) {
		(void) vs_unlock(&sm_removedEntities.lock);
		IB_EXIT(__func__, VSTATUS_BAD);
		return VSTATUS_BAD;
	}

	rp = sm_removedEntities_removePortByIndex(rn, portp->index);
	if (rp != NULL)
		(void) vs_pool_free(&sm_pool, rp);

	// no more ports? remove node
	if (rn->ports == NULL) {
		(void) sm_removedEntities_removeNode(rn, NULL);
		(void) vs_pool_free(&sm_pool, rn);
	}

	(void) vs_unlock(&sm_removedEntities.lock);

	IB_EXIT(__func__, VSTATUS_OK);
	return VSTATUS_OK;
}

void
sm_removedEntities_displayPorts(void)
{
	cl_map_item_t *mi;
	RemovedNode_t *rn;
	RemovedPort_t *rp;
	char reason[32];

	if (topology_passcount < 1) {
		sysPrintf("\nSM is currently in the %s state, count = %d\n\n",
				  sm_getStateText(sm_state), (int) sm_smInfo.ActCount);
		return;
	}

	(void) vs_lock(&sm_removedEntities.lock);

	sysPrintf("Disabled Ports:\n");

	mi = cl_qmap_head(&sm_removedEntities.nodeMap);
	while (mi != cl_qmap_end(&sm_removedEntities.nodeMap)) {
		rn = (RemovedNode_t *) cl_qmap_obj((const cl_map_obj_t * const) mi);
		if (rn->ports != NULL) {
			sysPrintf("  Node " FMT_U64 ": %s\n", rn->guid, rn->desc.NodeString);
			for (rp = rn->ports; rp != NULL; rp = rp->next) {
				sm_removedEntities_reasonToString(rp->reason, reason, sizeof(reason));
				sysPrintf("    Port %3u: %s\n", (unsigned int) rp->index, reason);
			}
		}
		mi = cl_qmap_next(mi);
	}

	(void) vs_unlock(&sm_removedEntities.lock);

	return;
}

void
sm_clearSwitchPortChange(Topology_t * topop)
{
	Node_t *switchp;

	for_all_switch_nodes(topop, switchp) {
		if (switchp->switchInfo.u1.s.PortStateChange)
			switchp->switchInfo.u1.s.PortStateChange = 0;
	}
}

void
sm_compactSwitchSpace(Topology_t * topop, bitset_t * switchbits)
{
	Node_t *nodep;
	int fidx, lidx, i, j, ij, ji, oldij, oldji;
	uint16_t *cost = NULL;
	SmPathPortmask_t *path = NULL;
	size_t numSws = switchbits->nset_m;
	size_t bytesCost = numSws * numSws * sizeof(uint16_t);
	size_t bytesPath = SM_PATH_SIZE(numSws);

	if (switchbits->nset_m == 0)
		return;

	if (switchbits->nset_m == topop->max_sws)
		return;

	if ((((topop->max_sws - switchbits->nset_m) * 100) / topop->max_sws) < 10) {
		// compact if sparse
		return;
	}

	/* Allocate space for the cost array. */
	if (topop->cost) {
		if (vs_pool_alloc(&sm_pool, bytesCost, (void *) &cost) != VSTATUS_OK) {
			return;
		}

		if (vs_pool_alloc(&sm_pool, bytesPath, (void *) &path) != VSTATUS_OK) {
			vs_pool_free(&sm_pool, (void *) &cost);
			return;
		}
	}

	for (fidx = bitset_find_first_zero(switchbits); fidx >= 0;
		 fidx = bitset_find_next_zero(switchbits, fidx + 1)) {

		if ((lidx = bitset_find_last_one(switchbits)) >= 0) {
			if (fidx > lidx)
				break;

			for (nodep = topop->switch_tail; nodep != NULL; nodep = nodep->type_prev) {
				if (nodep->swIdx == lidx) {
					sm_topop->routingModule->funcs.process_swIdx_change(sm_topop, lidx, fidx, lidx);

					nodep->swIdx = fidx;
					bitset_set(switchbits, fidx);
					bitset_clear(switchbits, lidx);

					if (topop->cost) {
						for (j = 0; j < lidx; j++) {
							ij = Index(fidx, j);
							ji = Index(j, fidx);

							if (j == fidx) {
								topop->cost[ij] = topop->cost[ji] = 0;
								topop->path[ij] = topop->path[ji] = SM_PATH_PORTMASK_EMPTY;
								continue;
							}

							oldij = Index(lidx, j);
							oldji = Index(j, lidx);
							topop->cost[ij] = topop->cost[ji] = topop->cost[oldij];

							topop->path[ij] = topop->path[oldij];
							topop->path[ji] = topop->path[oldji];
						}
					}
					break;
				}
			}
		}
	}

	if (cost) {
		for (i = 0; i < numSws; i++) {
			(void) memcpy((void *) (cost + (i * numSws)),
						  (void *) (topop->cost + (i * topop->max_sws)),
						  numSws * sizeof(uint16_t));
		}

		(void) vs_pool_free(&sm_pool, (void *) topop->cost);

		topop->cost = cost;
		topop->bytesCost = bytesCost;
	}

	if (path) {
		for (i = 0; i < numSws; i++) {
			(void) memcpy((void *) (path + SM_PATH_OFFSET(i, numSws)),
						  (void *) (topop->path + SM_PATH_OFFSET(i, topop->max_sws)),
						  SM_PATH_SWITCH_SPAN(numSws));
		}

		(void) vs_pool_free(&sm_pool, (void *) topop->path);

		topop->path = path;
		topop->bytesPath = bytesPath;
	}

	topop->max_sws = switchbits->nset_m;

	return;
}

/*
 * sm_log_scvl_row - Helper: log one 16-entry row of an SC->VL or SC->SC table.
 * caller   : name of the calling function, passed through to IB_LOG_INFINI_INFO_FMT
 * val_label: value header string (e.g. "VL:" or "SC':")
 * vals     : array of STL_VL (or STL_SC) values, indexed by SC
 * start    : first SC index in this row (0 or 16)
 */
static void
sm_log_scvl_row(const char *caller, const char *val_label,
                const uint8_t *vals, int start)
{
	IB_LOG_INFINI_INFO_FMT(caller,
	    "         SC: %02d %02d %02d %02d %02d %02d %02d %02d"
	    " %02d %02d %02d %02d %02d %02d %02d %02d",
	    start+ 0, start+ 1, start+ 2, start+ 3,
	    start+ 4, start+ 5, start+ 6, start+ 7,
	    start+ 8, start+ 9, start+10, start+11,
	    start+12, start+13, start+14, start+15);
	IB_LOG_INFINI_INFO_FMT(caller,
	    "         %s%02d %02d %02d %02d %02d %02d %02d %02d"
	    " %02d %02d %02d %02d %02d %02d %02d %02d",
	    val_label,
	    vals[start+ 0], vals[start+ 1], vals[start+ 2], vals[start+ 3],
	    vals[start+ 4], vals[start+ 5], vals[start+ 6], vals[start+ 7],
	    vals[start+ 8], vals[start+ 9], vals[start+10], vals[start+11],
	    vals[start+12], vals[start+13], vals[start+14], vals[start+15]);
}

/*
 * sm_log_routing_tables_for_link - Log SCtoSC, SCtoVLnt, SCtoVLr, and
 * SitSCtoVLt routing tables for one link (ingress_portp -> egress_portno)
 * in the format produced by "opareport -o comps -d 15".
 *
 * ingress_portp : the port on which packets arrive at the switch
 * egress_portno : the egress port number on the same switch
 * egress_portp  : Port_t* for the egress port (may be NULL if unavailable)
 */
static void
sm_log_routing_tables_for_link(const char *caller,
                                Port_t *ingress_portp,
                                uint8_t egress_portno,
                                Port_t *egress_portp,
                                uint8_t next_egress_portno)
{
	int sc;
	uint8_t scsc_vals[STL_MAX_SCS];
	uint8_t scvlnt_vals[STL_MAX_SCS];
	uint8_t scvlr_vals[STL_MAX_SCS];
	uint8_t sit_vl[4][STL_MAX_SCS];

	if (!sm_valid_port(ingress_portp))
		return;

	/*
	 * SCtoSC: keyed on (ingress port, egress port).
	 * sm_lookupPortDataSCSCMap takes (ingress_portp, egress_portno-1, extended).
	 * Port 0 has no SCSC entry; egress_portno must be >= 1.
	 */
	if (egress_portno >= 1) {
		STL_SCSCMAP *scscMap = sm_lookupPortDataSCSCMap(ingress_portp,
		                                                 egress_portno - 1, 0);
		if (scscMap) {
			for (sc = 0; sc < STL_MAX_SCS; sc++)
				scsc_vals[sc] = scscMap->SCSCMap[sc].SC;
			IB_LOG_INFINI_INFO_FMT(caller,
			    "     SCtoSC (ingress port %u -> egress port %u):",
			    ingress_portp->index, egress_portno);
			sm_log_scvl_row(caller, "SC':", scsc_vals,  0);
			sm_log_scvl_row(caller, "SC':", scsc_vals, 16);
		}
	}

	/*
	 * SCtoVLnt: non-time-triggered SC->VL mapping, stored on the egress port.
	 */
	if (sm_valid_port(egress_portp)) {
		for (sc = 0; sc < STL_MAX_SCS; sc++)
			scvlnt_vals[sc] = egress_portp->portData->scvlntMap.SCVLMap[sc].VL;
		IB_LOG_INFINI_INFO_FMT(caller,
		    "     SCtoVLnt (egress port %u):", egress_portno);
		sm_log_scvl_row(caller, "VL: ", scvlnt_vals,  0);
		sm_log_scvl_row(caller, "VL: ", scvlnt_vals, 16);
	}

	/*
	 * SCtoVLr: receive-side SC->VL mapping, stored on the ingress port.
	 */
	{
		for (sc = 0; sc < STL_MAX_SCS; sc++)
			scvlr_vals[sc] = ingress_portp->portData->scvlrMap.SCVLMap[sc].VL;
		IB_LOG_INFINI_INFO_FMT(caller,
		    "     SCtoVLr (ingress port %u):", ingress_portp->index);
		sm_log_scvl_row(caller, "VL: ", scvlr_vals,  0);
		sm_log_scvl_row(caller, "VL: ", scvlr_vals, 16);
	}

	/*
	 * SCtoVLt: time-triggered SC->VL mapping, stored on the egress port.
	 */
	if (sm_valid_port(egress_portp)) {
		uint8_t scvlt_vals[STL_MAX_SCS];
		for (sc = 0; sc < STL_MAX_SCS; sc++)
			scvlt_vals[sc] = egress_portp->portData->scvltMap.SCVLMap[sc].VL;
		IB_LOG_INFINI_INFO_FMT(caller,
		    "     SCtoVLt (egress port %u):", egress_portno);
		sm_log_scvl_row(caller, "VL: ", scvlt_vals,  0);
		sm_log_scvl_row(caller, "VL: ", scvlt_vals, 16);
	}

	/*
	 * SitSCtoVLt: situation-based SC->VLt mapping.
	 * Keyed on (ingress port, egress port); each SC entry encodes four
	 * situations.  Decode using SIT_SC2VLT union.
	 */
	{
		/*
		 * IsSitSCVLtSupported is only set on switch port 0; it applies to
		 * all physical ports on the switch.  Look up port 0 of the owning
		 * node to check the capability bit.
		 */
		Node_t *sw_nodep = (Node_t *)ingress_portp->portData->nodePtr;
		Port_t *sw_port0 = sw_nodep ? sm_get_port(sw_nodep, 0) : NULL;
		int sit_supported = sm_valid_port(sw_port0) &&
		    sw_port0->portData->portInfo.CapabilityMask4.s.IsSitSCVLtSupported;
	/* next_egress_portno comes from sm_get_route() (see the 0x7f/0xff
	 * "no route" note above) - treat both invalid sentinels the same way
	 * here so an HFT "no route" (0x7f) isn't mistaken for a real egress
	 * port index into the SitSCtoVLt map. */
	if (next_egress_portno >= 1 && next_egress_portno != 0xff && next_egress_portno != 0x7f && sit_supported) {
		/*
		 * SitSCtoVLt is keyed on (ingress_portp, outport) where outport is
		 * the egress port on the *same switch as ingress_portp* toward the
		 * destination — i.e. next_egress_portno, not egress_portno (which
		 * is the port on the *previous* switch).
		 */
		STL_SIT_SCVLTMAP *sitMap = sm_lookupPortDataSitSCVLTMap(ingress_portp,
		                                                          (next_egress_portno - 1));
		if (!sitMap) {
			IB_LOG_INFINI_INFO_FMT(caller,
			    "     SitSCtoVLt (ingress port %u -> egress port %u): Not Available",
			    ingress_portp->index, next_egress_portno);
		} else {
			int sit;
			for (sc = 0; sc < STL_MAX_SCS; sc++) {
				SIT_SC2VLT sv;
				sv.AsReg16 = sitMap->SitSC2VLtMap[sc].s.Sit0ScVl;
				sit_vl[0][sc] = sv.s.VL;
				sv.AsReg16 = sitMap->SitSC2VLtMap[sc].s.Sit1ScVl;
				sit_vl[1][sc] = sv.s.VL;
				sv.AsReg16 = sitMap->SitSC2VLtMap[sc].s.Sit2ScVl;
				sit_vl[2][sc] = sv.s.VL;
				sv.AsReg16 = sitMap->SitSC2VLtMap[sc].s.Sit3ScVl;
				sit_vl[3][sc] = sv.s.VL;
			}
		IB_LOG_INFINI_INFO_FMT(caller,
		    "      SitSCtoVLt (ingress port %u -> egress port %u):",
		    ingress_portp->index, next_egress_portno);
			for (sit = 0; sit < 4; sit++) {
				IB_LOG_INFINI_INFO_FMT(caller,
				    "         SIT%d SC: %02d %02d %02d %02d %02d %02d %02d %02d"
				    " %02d %02d %02d %02d %02d %02d %02d %02d",
				    sit,
				     0,  1,  2,  3,  4,  5,  6,  7,
				     8,  9, 10, 11, 12, 13, 14, 15);
				IB_LOG_INFINI_INFO_FMT(caller,
				    "              VL: %02d %02d %02d %02d %02d %02d %02d %02d"
				    " %02d %02d %02d %02d %02d %02d %02d %02d",
				    sit_vl[sit][ 0], sit_vl[sit][ 1],
				    sit_vl[sit][ 2], sit_vl[sit][ 3],
				    sit_vl[sit][ 4], sit_vl[sit][ 5],
				    sit_vl[sit][ 6], sit_vl[sit][ 7],
				    sit_vl[sit][ 8], sit_vl[sit][ 9],
				    sit_vl[sit][10], sit_vl[sit][11],
				    sit_vl[sit][12], sit_vl[sit][13],
				    sit_vl[sit][14], sit_vl[sit][15]);
				IB_LOG_INFINI_INFO_FMT(caller,
				    "         SIT%d SC: %02d %02d %02d %02d %02d %02d %02d %02d"
				    " %02d %02d %02d %02d %02d %02d %02d %02d",
				    sit,
				    16, 17, 18, 19, 20, 21, 22, 23,
				    24, 25, 26, 27, 28, 29, 30, 31);
				IB_LOG_INFINI_INFO_FMT(caller,
				    "              VL: %02d %02d %02d %02d %02d %02d %02d %02d"
				    " %02d %02d %02d %02d %02d %02d %02d %02d",
				    sit_vl[sit][16], sit_vl[sit][17],
				    sit_vl[sit][18], sit_vl[sit][19],
				    sit_vl[sit][20], sit_vl[sit][21],
				    sit_vl[sit][22], sit_vl[sit][23],
				    sit_vl[sit][24], sit_vl[sit][25],
				    sit_vl[sit][26], sit_vl[sit][27],
				    sit_vl[sit][28], sit_vl[sit][29],
				    sit_vl[sit][30], sit_vl[sit][31]);
			}
		}
	}
	}
}

/*
 * sm_log_bct_for_port - Log the Buffer Control Table for a port in the format
 * produced by "opasmaquery -o bfrctrl".  VLs where both TxDedicatedLimit and
 * TxSharedLimit are zero are omitted to reduce log volume.
 */
static void
sm_log_bct_for_port(const char *caller, Port_t *portp)
{
	int vl;
	const STL_BUFFER_CONTROL_TABLE *bct;

	if (!sm_valid_port(portp))
		return;

	bct = &portp->portData->bufCtrlTable;

	IB_LOG_INFINI_INFO_FMT(caller,
	    "    BCT Port %u: Global Shared(AU): %u",
	    portp->index, bct->TxOverallSharedLimit);

	for (vl = 0; vl < STL_MAX_VLS; vl++) {
		uint16_t ded = bct->VL[vl].TxDedicatedLimit;
		uint16_t shr = bct->VL[vl].TxSharedLimit;
		if (ded == 0 && shr == 0)
			continue;
		IB_LOG_INFINI_INFO_FMT(caller,
		    "    VL%2d : D: %8u, S: %8u",
		    vl, ded, shr);
	}
}

/*
 * sm_log_path_to_port - Log the hop-by-hop LFT-routed path from the SM to
 * a destination port, in a format similar to "opareport -o route".
 *
 * Walks the in-memory LFT from the SM's own LID to dst_portp->portData->lid.
 * The complete path is logged first (all route lines), then the Buffer Control
 * Table details for each port in the path are logged as a second section.
 *
 * Path section format (one link = two lines):
 *   Rate NodeGUID          Port PortName  Type  Node Name
 *   ->   NodeGUID          Port PortName  Type  Node Name
 * followed by "N Links Traversed".
 *
 * BCT section format (one entry per port pair per link):
 *   BCT Port N: Global Shared(AU): X
 *   VL N : D: X, S: X
 *   ...
 *
 * Error conditions (missing LFT entry, invalid port, unreachable neighbor)
 * are logged inline within the path section and terminate the walk early.
 *
 * Parameters:
 *   caller    - string identifying the calling function (for log prefix)
 *   topop     - topology to walk (typically &old_topology)
 *   dst_portp - destination port (the port that failed the LR probe)
 */
void
sm_log_path_to_port(const char *caller, Topology_t *topop, Port_t *dst_portp, uint32_t debug_level)
{
	/*
	 * Store up to 64 port pairs (egress + ingress) encountered during the
	 * walk so we can log the full path first, then replay BCTs and routing
	 * tables afterward.
	 */
#define SM_LOG_PATH_MAX_LINKS 64
	struct {
		Port_t  *egress;
		uint8_t  egress_portno;     /* egress port# on the node that owns egress */
		Port_t  *ingress;
		uint8_t  next_egress_portno; /* egress port# on the node that owns ingress
		                              * (i.e. the next hop's egress from that switch);
		                              * used for SitSCtoVLt lookup on the ingress port */
	} link_ports[SM_LOG_PATH_MAX_LINKS];

	Node_t   *src_nodep, *cur_nodep, *next_nodep, *dst_nodep;
	Port_t   *src_portp, *egress_portp, *ingress_portp;
	STL_LID   dlid;
	uint8_t   egress_portno;
	uint32_t  links = 0;
	uint8_t   sc = 0;
	boolean   complete = FALSE;

	if (!debug_level || !topop || !dst_portp || !sm_valid_port(dst_portp))
		return;

	dlid = dst_portp->portData->lid;

	src_portp = sm_find_active_port_lid(topop, sm_lid);
	if (!src_portp) {
		IB_LOG_WARN_FMT(caller,
		    "sm_log_path_to_port: cannot find SM port for LID 0x%08X", sm_lid);
		return;
	}

	src_nodep = sm_find_port_node(topop, src_portp);
	if (!src_nodep) {
		IB_LOG_WARN_FMT(caller,
		    "sm_log_path_to_port: cannot find SM node for LID 0x%08X", sm_lid);
		return;
	}

	dst_nodep = sm_find_port_node(topop, dst_portp);
	if (!dst_nodep) {
		/*
		 * Diagnostic-only: dst_nodep is used below purely as a
		 * "we've reached the destination switch" shortcut
		 * (next_nodep == dst_nodep). If it can't be resolved, that
		 * shortcut simply never fires and the walk falls back to
		 * relying solely on the NodeType != NI_TYPE_SWITCH terminator
		 * (a CA/router destination ends the walk when cur_nodep is no
		 * longer a switch) or one of the other break conditions below
		 * (no LFT entry, invalid port, hop-count limit). Warn here so
		 * a "Route Incomplete" or max-hop-count result in that case is
		 * not mistaken for an actual routing problem.
		 */
		IB_LOG_WARN_FMT(caller,
		    "sm_log_path_to_port: cannot find destination node for LID 0x%04X;"
		    " completion will rely on the non-switch terminator",
		    dlid);
	}

	IB_LOG_INFINI_INFO_FMT(caller,
	    "Route from SM LID 0x%04X to destination LID 0x%04X:",
	    sm_lid, dlid);
	IB_LOG_INFINI_INFO_FMT(caller,
	    "    Rate NodeGUID             Port PortName  Type  Node Name");

	/*
	 * If the SM is on an HFI, log the HFI's uplink as the first "from"
	 * entry and advance cur_nodep to the directly connected switch.
	 */
	if (src_nodep->nodeInfo.NodeType == NI_TYPE_CA) {
		Port_t *hfi_portp = sm_get_port(src_nodep, src_portp->index);
		if (!sm_valid_port(hfi_portp)) {
			IB_LOG_WARN_FMT(caller,
			    "    (SM HFI uplink port invalid)");
			return;
		}
		uint8_t rate = linkWidthToRate(hfi_portp->portData);
		IB_LOG_INFINI_INFO_FMT(caller,
		    "    %4s 0x%016"CS64x" %3u %-8s  %2s  %.*s",
		    StlStaticRateToText(rate),
		    src_nodep->nodeInfo.NodeGUID,
		    hfi_portp->index,
		    /* STL_PORT_INFO.PortName is unavailable without GEN2_FM_ENABLE. */
		    sm_GetLogPortName(hfi_portp),
		    StlNodeTypeToText(src_nodep->nodeInfo.NodeType),
		    STL_NODE_DESCRIPTION_ARRAY_SIZE,
		    sm_nodeDescString(src_nodep));
		cur_nodep = sm_find_node(topop, hfi_portp->nodeno);
		if (!cur_nodep) {
			IB_LOG_WARN_FMT(caller,
			    "    (cannot find neighbor node of SM HFI)");
			return;
		}
		ingress_portp = sm_get_port(cur_nodep, hfi_portp->portno);
		IB_LOG_INFINI_INFO_FMT(caller,
		    "    %4s 0x%016"CS64x" %3u %-8s  %2s  %.*s",
		    "->",
		    cur_nodep->nodeInfo.NodeGUID,
		    hfi_portp->portno,
		    /* STL_PORT_INFO.PortName is unavailable without GEN2_FM_ENABLE.
		     * An invalid ingress_portp now logs "Unknown" (previously an
		     * empty field). */
		    sm_GetLogPortName(ingress_portp),
		    StlNodeTypeToText(cur_nodep->nodeInfo.NodeType),
		    STL_NODE_DESCRIPTION_ARRAY_SIZE,
		    sm_nodeDescString(cur_nodep));
		link_ports[links].egress             = hfi_portp;
		link_ports[links].egress_portno      = hfi_portp->index;
		link_ports[links].ingress            = sm_valid_port(ingress_portp) ? ingress_portp : NULL;
		/* For the HFI uplink, the ingress port lands on cur_nodep (a switch).
		 * Compute that switch's egress port toward dlid for SitSCtoVLt. */
		if (cur_nodep->nodeInfo.NodeType == NI_TYPE_SWITCH && cur_nodep->lft) {
			uint8_t next_sc = 0;
			link_ports[links].next_egress_portno =
			    sm_get_route(topop, cur_nodep, 0, dlid, &next_sc);
		} else {
			link_ports[links].next_egress_portno = 0xff;
		}
		links++;
	} else {
		cur_nodep = src_nodep;
	}

	/*
	 * Walk the LFT hop by hop.  Each iteration logs one switch-to-neighbor
	 * link (two lines: the egress port, then the "-> ingress" port) and
	 * records the port pair for the BCT section logged afterward.
	 */
	while (links < SM_LOG_PATH_MAX_LINKS) {
		if (cur_nodep->nodeInfo.NodeType != NI_TYPE_SWITCH) {
			complete = TRUE;
			break;
		}

		if (!cur_nodep->lft) {
			Port_t *p0 = sm_get_port(cur_nodep, 0);
			STL_LID cur_lid = sm_valid_port(p0) ? p0->portData->lid : 0;
			IB_LOG_WARN_FMT(caller,
			    "    (switch \"%s\" NodeGUID 0x%016"CS64x
			    " LID 0x%04X has no LFT)",
			    sm_nodeDescString(cur_nodep),
			    cur_nodep->nodeInfo.NodeGUID, cur_lid);
			break;
		}

		egress_portno = sm_get_route(topop, cur_nodep, 0, dlid, &sc);

		/* sm_get_route() normalizes HFT's internal "no route" sentinel (0x7f,
		 * the all-1s value of the 7-bit PortNum bitfield used by LFT FGAR and
		 * HFT routing tables) to 0xff on most paths, but treat 0x7f as
		 * equally invalid here defensively - unprogrammed table entries and
		 * FGAR/HFT routing tables both use 0x7f (with the Xbit override bit
		 * held separately) to mean "no route", distinct from the plain LFT
		 * convention of 0xff. See sm_routing_hft.c selectRoute()'s
		 * "route == 0x7f ? 0xff : route" normalization for the sibling case. */
		if (egress_portno == 0xff || egress_portno == 0x7f) {
			Port_t *p0 = sm_get_port(cur_nodep, 0);
			STL_LID cur_lid = sm_valid_port(p0) ? p0->portData->lid : 0;
			IB_LOG_WARN_FMT(caller,
			    "    (switch \"%s\" NodeGUID 0x%016"CS64x
			    " LID 0x%04X: no LFT entry for DLID 0x%04X - routing hole)",
			    sm_nodeDescString(cur_nodep),
			    cur_nodep->nodeInfo.NodeGUID, cur_lid, dlid);
			break;
		}

		egress_portp = sm_get_port(cur_nodep, egress_portno);
		if (!sm_valid_port(egress_portp)) {
			IB_LOG_WARN_FMT(caller,
			    "    (switch \"%s\" NodeGUID 0x%016"CS64x
			    " egress port %u is invalid)",
			    sm_nodeDescString(cur_nodep),
			    cur_nodep->nodeInfo.NodeGUID, egress_portno);
			break;
		}

		uint8_t rate = linkWidthToRate(egress_portp->portData);
		IB_LOG_INFINI_INFO_FMT(caller,
		    "    %4s 0x%016"CS64x" %3u %-8s  %2s  %.*s",
		    StlStaticRateToText(rate),
		    cur_nodep->nodeInfo.NodeGUID,
		    egress_portno,
		    /* STL_PORT_INFO.PortName is unavailable without GEN2_FM_ENABLE. */
		    sm_GetLogPortName(egress_portp),
		    StlNodeTypeToText(cur_nodep->nodeInfo.NodeType),
		    STL_NODE_DESCRIPTION_ARRAY_SIZE,
		    sm_nodeDescString(cur_nodep));

		next_nodep = sm_find_node(topop, egress_portp->nodeno);
		if (!next_nodep) {
			IB_LOG_WARN_FMT(caller,
			    "    (cannot find neighbor node at index %u)",
			    egress_portp->nodeno);
			break;
		}

		ingress_portp = sm_get_port(next_nodep, egress_portp->portno);
		IB_LOG_INFINI_INFO_FMT(caller,
		    "    %4s 0x%016"CS64x" %3u %-8s  %2s  %.*s",
		    "->",
		    next_nodep->nodeInfo.NodeGUID,
		    egress_portp->portno,
		    /* STL_PORT_INFO.PortName is unavailable without GEN2_FM_ENABLE.
		     * An invalid ingress_portp now logs "Unknown" (previously an
		     * empty field). */
		    sm_GetLogPortName(ingress_portp),
		    StlNodeTypeToText(next_nodep->nodeInfo.NodeType),
		    STL_NODE_DESCRIPTION_ARRAY_SIZE,
		    sm_nodeDescString(next_nodep));

		link_ports[links].egress          = egress_portp;
		link_ports[links].egress_portno   = egress_portno;
		link_ports[links].ingress         = sm_valid_port(ingress_portp) ? ingress_portp : NULL;
		/*
		 * next_egress_portno is the egress port on next_nodep (the switch
		 * that owns ingress_portp) toward dlid.  This is the outport used
		 * to key the SitSCtoVLt map on ingress_portp.  Compute it now
		 * while we still have next_nodep in scope; it will be 0xff if
		 * next_nodep is not a switch or has no LFT entry.
		 */
		if (next_nodep->nodeInfo.NodeType == NI_TYPE_SWITCH && next_nodep->lft) {
			uint8_t next_sc = 0;
			link_ports[links].next_egress_portno =
			    sm_get_route(topop, next_nodep, 0, dlid, &next_sc);
		} else {
			link_ports[links].next_egress_portno = 0xff;
		}
		links++;

		if (next_nodep == dst_nodep) {
			complete = TRUE;
			break;
		}

		cur_nodep = next_nodep;
	}

	if (links >= SM_LOG_PATH_MAX_LINKS) {
		IB_LOG_WARN_FMT(caller,
		    "    (path walk exceeded maximum hop count - possible routing loop)");
	} else if (complete) {
		IB_LOG_INFINI_INFO_FMT(caller, "    %u Links Traversed", links);
	} else {
		IB_LOG_WARN_FMT(caller, "    Route Incomplete (%u links before error)", links);
	}

	if (debug_level <= 2)
		return;

	/*
	 * Second pass: log BCT details for every port pair collected above.
	 * This keeps the path summary contiguous in the log, followed by the
	 * detailed buffer allocation data for each link.
	 */
	if (links > 0) {
		uint32_t i;
		IB_LOG_INFINI_INFO_FMT(caller, "Buffer Control Tables for path:");
		for (i = 0; i < links; i++) {
			IB_LOG_INFINI_INFO_FMT(caller, "  Link %u egress:", i + 1);
			sm_log_bct_for_port(caller, link_ports[i].egress);
			if (link_ports[i].ingress) {
				IB_LOG_INFINI_INFO_FMT(caller, "  Link %u ingress:", i + 1);
				sm_log_bct_for_port(caller, link_ports[i].ingress);
			}
		}
	}

	/*
	 * Third pass: log SCtoSC, SCtoVLnt, SCtoVLr, and SitSCtoVLt routing
	 * tables for each link in the path.  These are only meaningful for
	 * switch-to-switch and HFI-to-switch links where the ingress port is
	 * on a switch.
	 */
	if (links > 0) {
		uint32_t i;
		IB_LOG_INFINI_INFO_FMT(caller, "Routing Tables for path:");
		for (i = 0; i < links; i++) {
			Port_t *ing = link_ports[i].ingress;
			if (!sm_valid_port(ing))
				continue;
			Node_t *ing_nodep = sm_find_port_node(topop, ing);
			if (!ing_nodep || ing_nodep->nodeInfo.NodeType != NI_TYPE_SWITCH)
				continue;
			IB_LOG_INFINI_INFO_FMT(caller,
			    "  Link %u: ingress port %u on switch \"%s\" NodeGUID 0x%016"CS64x
			    " -> egress port %u:",
			    i + 1, ing->index,
			    sm_nodeDescString(ing_nodep),
			    ing_nodep->nodeInfo.NodeGUID,
			    link_ports[i].egress_portno);
			sm_log_routing_tables_for_link(caller, ing,
			                               link_ports[i].egress_portno,
			                               link_ports[i].egress,
			                               link_ports[i].next_egress_portno);
		}
	}
#undef SM_LOG_PATH_MAX_LINKS
}

/*
 * Per-sweep caps and interval for sm_log_mc_groups throttling.
 *
 * SM_LOG_MC_GROUPS_SWEEP_INTERVAL: full per-member detail is emitted only
 *   once every this many sweeps; between intervals only changed groups are
 *   summarised in a single line.
 * SM_LOG_MC_GROUPS_MAX_GROUPS: maximum number of groups logged per sweep.
 * SM_LOG_MC_GROUPS_MAX_MEMBERS: maximum members/missing-ports logged per group.
 */
#define SM_LOG_MC_GROUPS_SWEEP_INTERVAL  10
#define SM_LOG_MC_GROUPS_MAX_GROUPS      20
#define SM_LOG_MC_GROUPS_MAX_MEMBERS     50

/*
 * Per-group snapshot used for delta suppression across sweeps.
 * Indexed by position in s_mc_snapshot[]; looked up by MGID comparison.
 */
typedef struct {
	IB_GID   mGid;
	uint32_t num_members;
	uint32_t num_not_joined;
	uint32_t last_logged_pass;
} McGroupSnapshot_t;

static McGroupSnapshot_t s_mc_snapshot[SM_LOG_MC_GROUPS_MAX_GROUPS];
static uint32_t          s_mc_snapshot_count = 0;

/*
 * Snapshot of a single MC group captured under sm_McGroups_lock.
 * All fields needed for logging are copied out so the lock can be
 * released before the (potentially expensive) topology scans.
 *
 * INVARIANT: SM_LOG_MC_MEMBER_MAX bounds both (a) how many member
 * GIDs are captured into McGroupSnap_t.members[] below, and (b) how
 * many of those members the not-joined scan is able to compare
 * against (see the "is_member" search over s->members[] later in
 * sm_log_mc_groups()). These two uses intentionally share one
 * constant so they cannot silently drift apart. A consequence is
 * that num_not_joined is only guaranteed accurate when
 * s->num_members <= SM_LOG_MC_MEMBER_MAX; for larger groups,
 * members_truncated is set and the not_joined_reliable flag
 * downstream suppresses/annotates the (otherwise possibly inflated)
 * num_not_joined count. If SM_LOG_MC_GROUPS_MAX_MEMBERS is ever
 * raised, no other change is required to keep this invariant valid
 * -- both uses derive from the single #define below.
 */
#define SM_LOG_MC_MEMBER_MAX  SM_LOG_MC_GROUPS_MAX_MEMBERS

typedef struct {
	uint64_t portGuid;
	uint8_t  state;
	IB_GID   portGid;
} McMemberSnap_t;

typedef struct {
	IB_GID         mGid;
	STL_LID        mLid;
	uint16_t       pKey;
	uint8_t        mtu;
	uint8_t        rate;
	uint8_t        life;
	uint8_t        sl;
	uint32_t       flowLabel;
	uint8_t        hopLimit;
	uint8_t        tClass;
	uint32_t       qKey;
	uint32_t       num_members;
	McMemberSnap_t members[SM_LOG_MC_MEMBER_MAX];
	boolean        members_truncated;
} McGroupSnap_t;

/*
 * sm_mc_snapshot_update - Insert or refresh a group's entry in the
 * delta-suppression table s_mc_snapshot[]. Shared by both the
 * between-interval summary path and the full-detail path of
 * sm_log_mc_groups() so the insert/update invariant lives in one place.
 *
 * "reliable" must be the caller's not_joined_reliable for this group
 * (i.e. !members_truncated). When the member snapshot was truncated,
 * num_not_joined may be inflated (real joined members past the
 * truncation point get miscounted as not-joined -- see the INVARIANT
 * comment above SM_LOG_MC_MEMBER_MAX). Storing that meaningless value
 * into s_mc_snapshot[] would make future cross-sweep delta comparisons
 * (see counts_changed in sm_log_mc_groups()) driven by garbage, so when
 * !reliable we deliberately leave any existing snapshot's num_not_joined
 * untouched (or seed a new entry with 0) rather than overwrite it with
 * the inflated count.
 */
static void
sm_mc_snapshot_update(int snap_idx, const IB_GID *mGid, uint32_t num_members,
    uint32_t num_not_joined, boolean reliable, uint32_t pass)
{
	if (snap_idx >= 0) {
		s_mc_snapshot[snap_idx].num_members     = num_members;
		if (reliable)
			s_mc_snapshot[snap_idx].num_not_joined = num_not_joined;
		s_mc_snapshot[snap_idx].last_logged_pass = pass;
	} else if (s_mc_snapshot_count < SM_LOG_MC_GROUPS_MAX_GROUPS) {
		int idx = (int)s_mc_snapshot_count++;
		s_mc_snapshot[idx].mGid             = *mGid;
		s_mc_snapshot[idx].num_members      = num_members;
		s_mc_snapshot[idx].num_not_joined   = reliable ? num_not_joined : 0;
		s_mc_snapshot[idx].last_logged_pass = pass;
	}
}

/*
 * sm_log_mc_groups - Log all multicast groups and their members in the format
 * produced by "opareport -o mcgroups".
 *
 * For each group, logs:
 *   MGID, MLID, PKey, Mtu, Rate, PktLifeTime, QKey, SL, FlowLabel, HopLimit, TClass
 *   Number of Group Members (real members, excluding the SM fake placeholder)
 *   Number of Expected Members Not Joined (active HFI ports with the group's PKey
 *     that have not submitted a McMemberRecord SET for this group)
 *   Per-member: PortGid, Membership type, Node name
 *
 * Throttling:
 *   - Full per-member detail is emitted only every SM_LOG_MC_GROUPS_SWEEP_INTERVAL
 *     sweeps (keyed on topology_passcount).
 *   - Between full-detail sweeps, a group is logged only when its (num_members,
 *     num_not_joined) counts differ from the last logged sweep.
 *   - At most SM_LOG_MC_GROUPS_MAX_GROUPS groups and SM_LOG_MC_GROUPS_MAX_MEMBERS
 *     members/missing-ports are logged per sweep; truncation is noted in the log.
 *
 * Lock discipline:
 *   sm_McGroups_lock is held only for the initial snapshot of the group list.
 *   All topology scans and log I/O are performed after the lock is released,
 *   so SA multicast join/leave/query handling is not serialised by this function.
 *   old_topology_lock (read) is acquired and released per-group during logging.
 *
 *   This function must NOT be called while new_topology_lock is held: per the
 *   lock ordering documented in sm_topology.c/sm_main.c (new_topology_lock
 *   must always be acquired before old_topology_lock, never the reverse),
 *   and per-group logging here repeatedly takes/releases old_topology_lock
 *   on its own, so calling this with new_topology_lock already held would
 *   invert that ordering. It is called from topology_main() only after
 *   new_topology_lock has been released for the just-completed sweep (i.e.
 *   after topology_copy()/topology_reregisters() have run and the sweep's
 *   new_topology_lock critical section has fully exited), so it never
 *   interleaves with sweep_functions[] and cannot delay the hot sweep path.
 */
void
sm_log_mc_groups(uint32_t debug_level)
{
	McGroup_t    *grp;
	McMember_t   *mbr;
	uint32_t      num_groups = 0;
	uint32_t      gi;
	boolean       full_detail_sweep;
	McGroupSnap_t *snaps = NULL;
	uint32_t       snap_count = 0;
	Status_t       lock_status;

	if (!debug_level)
		return;

	full_detail_sweep = (topology_passcount % SM_LOG_MC_GROUPS_SWEEP_INTERVAL == 0);

	/*
	 * Phase 1: snapshot the group list under sm_McGroups_lock.
	 * Copy all fields needed for logging into a local array so the lock
	 * can be released before the topology scans.  At most
	 * SM_LOG_MC_GROUPS_MAX_GROUPS groups are captured.
	 *
	 * If the lock cannot be acquired, do NOT walk/copy the shared MC
	 * group list unlocked -- that would race with SA join/leave/query
	 * handling. Skip this sweep's diagnostic logging entirely instead.
	 */
	lock_status = vs_lock(&sm_McGroups_lock);
	if (lock_status != VSTATUS_OK) {
		IB_LOG_WARN_FMT(__func__,
		    "sm_log_mc_groups: vs_lock(sm_McGroups_lock) failed (status %d),"
		    " skipping this sweep's diagnostic logging",
		    lock_status);
		return;
	}

	for_all_multicast_groups(grp)
		num_groups++;

	if (num_groups > 0) {
		uint32_t alloc_count = (num_groups < SM_LOG_MC_GROUPS_MAX_GROUPS)
		                       ? num_groups : SM_LOG_MC_GROUPS_MAX_GROUPS;
		if (vs_pool_alloc(&sm_pool,
		                  alloc_count * sizeof(McGroupSnap_t),
		                  (void **)&snaps) != VSTATUS_OK) {
			(void)vs_unlock(&sm_McGroups_lock);
			IB_LOG_WARN_FMT(__func__,
			    "sm_log_mc_groups: failed to allocate snapshot buffer,"
			    " skipping this sweep");
			return;
		}

		for_all_multicast_groups(grp) {
			McGroupSnap_t *s;
			uint32_t       mi = 0;

			if (snap_count >= alloc_count)
				break;

			s = &snaps[snap_count++];
			s->mGid      = grp->mGid;
			s->mLid      = grp->mLid;
			s->pKey      = grp->pKey;
			s->mtu       = grp->mtu;
			s->rate      = grp->rate;
			s->life      = grp->life;
			s->sl        = grp->sl;
			s->flowLabel = grp->flowLabel;
			s->hopLimit  = grp->hopLimit;
			s->tClass    = grp->tClass;
			s->qKey      = grp->qKey;
			s->num_members      = 0;
			s->members_truncated = FALSE;

			for_all_multicast_members(grp, mbr) {
				if (mbr->portGuid == SA_FAKE_MULTICAST_GROUP_MEMBER)
					continue;
				s->num_members++;
				if (mi < SM_LOG_MC_MEMBER_MAX) {
					s->members[mi].portGuid = mbr->portGuid;
					s->members[mi].state    = mbr->state;
					memcpy(s->members[mi].portGid.Raw,
					       mbr->record.RID.PortGID.Raw,
					       sizeof(IB_GID));
					mi++;
				} else {
					s->members_truncated = TRUE;
				}
			}
		}
	}

	(void)vs_unlock(&sm_McGroups_lock);

	if (!snaps)
		return;

	/*
	 * Phase 2: for each snapshotted group, scan the topology (without
	 * holding sm_McGroups_lock) to find ports that have the group's PKey
	 * but have not joined.  The two previously separate topology scans
	 * (count pass + log pass) are collapsed into one: ports are counted
	 * and their details buffered in a single walk, then logged afterward.
	 */
	{
		boolean  header_logged = FALSE;
		uint32_t groups_logged = 0;

		for (gi = 0; gi < snap_count; gi++) {
			McGroupSnap_t *s = &snaps[gi];
			uint16_t       bare_pkey = PKEY_VALUE(s->pKey);
			uint32_t       num_not_joined = 0;
			int            snap_idx;
			boolean        counts_changed;
			char           life_buf[8];
			uint32_t       si;

			/*
			 * Enforce per-sweep group cap; log a truncation warning once.
			 */
			if (groups_logged >= SM_LOG_MC_GROUPS_MAX_GROUPS) {
				IB_LOG_WARN_FMT(__func__,
				    "MC group log truncated: reached cap of %u groups per sweep "
				    "(%u total groups); remaining groups suppressed this sweep",
				    SM_LOG_MC_GROUPS_MAX_GROUPS, num_groups);
				break;
			}

			/*
			 * Single topology scan: count missing ports and buffer their
			 * details for logging.  Holding old_topology_lock (read) only
			 * for this one pass per group.
			 *
			 * Missing-port details are stored in a fixed-size local array;
			 * overflow is noted and a truncation warning is logged later.
			 */
			{
				typedef struct {
					IB_GID   gid;
					uint64_t guid;
					STL_LID  lid;
					char     node_name[NODE_DESCRIPTION_ARRAY_SIZE + 1];
				} MissingPort_t;

				MissingPort_t missing[SM_LOG_MC_GROUPS_MAX_MEMBERS];
				uint32_t      missing_count = 0;
				boolean       missing_truncated = FALSE;
				boolean       not_joined_reliable;
				Node_t       *nodep;
				Port_t       *portp;

				(void)vs_rdlock(&old_topology_lock);
				for_all_nodes(&old_topology, nodep) {
					if (nodep->nodeInfo.NodeType != NI_TYPE_CA)
						continue;
					for_all_end_ports(nodep, portp) {
						int     pi;
						IB_GID  gid;
						boolean has_pkey = FALSE;
						boolean is_member;
						uint32_t mj;

						if (!sm_valid_port(portp) ||
						    portp->state < IB_PORT_ACTIVE)
							continue;

						for (pi = 0; pi < SM_PKEYS; pi++) {
							if (PKEY_VALUE(portp->portData->pPKey[pi].AsReg16)
							    == bare_pkey) {
								has_pkey = TRUE;
								break;
							}
						}
						if (!has_pkey)
							continue;

						memcpy(gid.Raw, portp->portData->gid, sizeof(IB_GID));
						BSWAP_IB_GID(&gid);

						/*
						 * Check membership against the snapshot (no
						 * sm_McGroups_lock needed — we compare GIDs from
						 * the snapshot taken earlier).
						 *
						 * NOTE: this loop can only see the first
						 * SM_LOG_MC_MEMBER_MAX members captured into
						 * s->members[] (see the INVARIANT comment on
						 * that #define above). When s->num_members
						 * exceeds SM_LOG_MC_MEMBER_MAX, members_truncated
						 * is set on the snapshot and num_not_joined
						 * computed below is therefore only accurate
						 * when s->num_members <= SM_LOG_MC_MEMBER_MAX;
						 * the not_joined_reliable flag further down
						 * reflects that and gates how the count is
						 * logged.
						 */
						is_member = FALSE;
						for (mj = 0; mj < s->num_members && mj < SM_LOG_MC_MEMBER_MAX; mj++) {
							if (memcmp(s->members[mj].portGid.Raw,
							           gid.Raw, sizeof(IB_GID)) == 0) {
								is_member = TRUE;
								break;
							}
						}
						if (is_member)
							continue;

						num_not_joined++;
						if (missing_count < SM_LOG_MC_GROUPS_MAX_MEMBERS) {
							/*
							 * portp->portData->gid is stored in network
							 * (wire) byte order (see sm_discovery.c
							 * ntoh64() construction). The comparison
							 * above already byte-swapped a local copy
							 * (BSWAP_IB_GID(&gid) at line ~7980) for
							 * membership matching, but that swapped
							 * copy is scoped to this loop iteration and
							 * not what we want to persist for logging
							 * anyway -- so swap this raw copy in place
							 * before storing it into missing[], matching
							 * the byte order FMT_GID expects when the
							 * caller logs missing[].gid later (FMT_GID
							 * performs no conversion of its own).
							 */
							memcpy(missing[missing_count].gid.Raw,
							       portp->portData->gid, sizeof(IB_GID));
							BSWAP_IB_GID(&missing[missing_count].gid);
							missing[missing_count].guid = portp->portData->guid;
							missing[missing_count].lid  = portp->portData->lid;
							strncpy(missing[missing_count].node_name,
							        sm_nodeDescString(nodep),
							        NODE_DESCRIPTION_ARRAY_SIZE);
							missing[missing_count].node_name[NODE_DESCRIPTION_ARRAY_SIZE] = '\0';
							missing_count++;
						} else {
							missing_truncated = TRUE;
						}
					}
				}
				(void)vs_rwunlock(&old_topology_lock);

				/*
				 * If the member snapshot was truncated (group has more
				 * than SM_LOG_MC_MEMBER_MAX members), the is_member
				 * comparison above could not see members past the
				 * truncation point, so any of those (actually joined)
				 * members would be miscounted above as "not joined".
				 * num_not_joined is therefore only reliable when the
				 * snapshot captured every member.
				 */
				not_joined_reliable = !s->members_truncated;

				/*
				 * Only log when there is join activity.
				 */
				if (s->num_members == 0 || num_not_joined == 0)
					continue;

				/*
				 * Delta suppression: look up this group's snapshot by MGID.
				 * If counts are unchanged and this is not a full-detail sweep, skip.
				 */
				snap_idx = -1;
				for (si = 0; si < s_mc_snapshot_count; si++) {
					if (memcmp(&s_mc_snapshot[si].mGid, &s->mGid, sizeof(IB_GID)) == 0) {
						snap_idx = (int)si;
						break;
					}
				}

				/*
				 * When !not_joined_reliable, num_not_joined may be
				 * inflated (see the INVARIANT comment above
				 * SM_LOG_MC_MEMBER_MAX), and sm_mc_snapshot_update()
				 * deliberately does not persist it into s_mc_snapshot[]
				 * below. Comparing against it here would therefore
				 * either always report "changed" (comparing a live
				 * inflated value against a stale/zeroed stored value)
				 * or compare against garbage; exclude it from the
				 * comparison in that case and rely on num_members alone.
				 */
				counts_changed = (snap_idx < 0 ||
				    s_mc_snapshot[snap_idx].num_members != s->num_members ||
				    (not_joined_reliable &&
				     s_mc_snapshot[snap_idx].num_not_joined != num_not_joined));

				if (!counts_changed && !full_detail_sweep)
					continue;

				if (!header_logged) {
					IB_LOG_INFINI_INFO_FMT(__func__,
					    "Multicast Group Summary (pass %u%s)",
					    topology_passcount,
					    full_detail_sweep ? ", full detail" : ", delta only");
					IB_LOG_INFINI_INFO_FMT(__func__,
					    "Number of MC Groups: %u", num_groups);
					header_logged = TRUE;
				}

				groups_logged++;

				/*
				 * On a between-interval sweep where only counts changed, emit a
				 * compact one-line summary and skip per-member detail.
				 */
				if (!full_detail_sweep) {
					IB_LOG_INFINI_INFO_FMT(__func__,
					    "MGID: 0x%016"CS64x":0x%016"CS64x
					    " members: %u not_joined: %s%u (changed)",
					    s->mGid.AsReg64s.H, s->mGid.AsReg64s.L,
					    s->num_members,
					    not_joined_reliable ? "" : "unreliable-truncated:",
					    num_not_joined);

					sm_mc_snapshot_update(snap_idx, &s->mGid, s->num_members,
					    num_not_joined, not_joined_reliable, topology_passcount);
					continue;
				}

				FormatTimeoutMult(life_buf, s->life);

				IB_LOG_INFINI_INFO_FMT(__func__,
				    "MGID: 0x%016"CS64x":0x%016"CS64x,
				    s->mGid.AsReg64s.H, s->mGid.AsReg64s.L);
				IB_LOG_INFINI_INFO_FMT(__func__,
				    "MLID: 0x%08x PKey: 0x%04x Mtu: %5s Rate: %4s PktLifeTime: %s",
				    s->mLid,
				    s->pKey,
				    IbMTUToText(s->mtu),
				    StlStaticRateToText(s->rate),
				    life_buf);
				IB_LOG_INFINI_INFO_FMT(__func__,
				    "QKey: 0x%08x SL: %2u FlowLabel: 0x%05x  HopLimit: 0x%02x  TClass:  0x%02x",
				    s->qKey,
				    (unsigned)s->sl,
				    s->flowLabel,
				    (unsigned)s->hopLimit,
				    (unsigned)s->tClass);

				IB_LOG_INFINI_INFO_FMT(__func__,
				    "Number of Group Members: %u", s->num_members);

				/*
				 * Log each real member from the snapshot.
				 * Resolve LID and node name under old_topology_lock.
				 * Capped at SM_LOG_MC_MEMBER_MAX entries (already enforced
				 * during snapshot; members_truncated flags overflow).
				 */
				if (debug_level > 1) {
					uint32_t mi;

					for (mi = 0; mi < s->num_members && mi < SM_LOG_MC_MEMBER_MAX; mi++) {
						const char *mem_type;
						Port_t     *mportp;
						const char *node_name = "(unknown)";
						STL_LID     mlid = 0;

						if (s->members[mi].state & MCMEMBER_STATE_FULL_MEMBER)
							mem_type = "Full";
						else if (s->members[mi].state & MCMEMBER_STATE_SENDONLY_FULL_MEMBER)
							mem_type = "SendOnlyFull";
						else if (s->members[mi].state & MCMEMBER_STATE_NON_MEMBER)
							mem_type = "NonMember";
						else if (s->members[mi].state & MCMEMBER_STATE_SENDONLY_NON_MEMBER)
							mem_type = "SendOnlyNonMember";
						else
							mem_type = "Unknown";

						(void)vs_rdlock(&old_topology_lock);
						mportp = sm_find_port_guid(&old_topology, s->members[mi].portGuid);
						if (mportp) {
							Node_t *mnodep = sm_find_port_node(&old_topology, mportp);
							if (mnodep)
								node_name = sm_nodeDescString(mnodep);
							mlid = mportp->portData->lid;
						}
						IB_LOG_INFINI_INFO_FMT(__func__,
						    "    PortGid: 0x%016"CS64x":0x%016"CS64x" LID: 0x%08x",
						    s->members[mi].portGid.AsReg64s.H,
						    s->members[mi].portGid.AsReg64s.L,
						    mlid);
						IB_LOG_INFINI_INFO_FMT(__func__,
						    "    Membership: %s Name: %s", mem_type, node_name);
						IB_LOG_INFINI_INFO_FMT(__func__, "     ");
						(void)vs_rwunlock(&old_topology_lock);
					}

					if (s->members_truncated)
						IB_LOG_WARN_FMT(__func__,
						    "MGID 0x%016"CS64x":0x%016"CS64x
						    " member log truncated at %u entries",
						    s->mGid.AsReg64s.H, s->mGid.AsReg64s.L,
						    SM_LOG_MC_MEMBER_MAX);
				}

				if (not_joined_reliable) {
					IB_LOG_INFINI_INFO_FMT(__func__,
					    "Number of Expected Members Not Joined: %u", num_not_joined);
				} else {
					IB_LOG_INFINI_INFO_FMT(__func__,
					    "Number of Expected Members Not Joined: %u (unreliable: "
					    "group member list was truncated at %u entries, so some"
					    " of these may actually be joined)",
					    num_not_joined, SM_LOG_MC_MEMBER_MAX);
				}

				/*
				 * Log missing ports from the buffer collected during the
				 * single topology scan above.
				 */
				{
					uint32_t mi;
					for (mi = 0; mi < missing_count; mi++) {
						IB_LOG_INFINI_INFO_FMT(__func__,
						    "    PortGid 0x%016"CS64x":0x%016"CS64x,
						    missing[mi].gid.AsReg64s.H,
						    missing[mi].gid.AsReg64s.L);
						IB_LOG_INFINI_INFO_FMT(__func__,
						    "    PortGUID "FMT_U64" LID: 0x%08x Node: %s",
						    missing[mi].guid,
						    missing[mi].lid,
						    missing[mi].node_name);
						IB_LOG_INFINI_INFO_FMT(__func__, "    ");
					}
					if (missing_truncated)
						IB_LOG_WARN_FMT(__func__,
						    "MGID 0x%016"CS64x":0x%016"CS64x
						    " missing-member log truncated at %u entries",
						    s->mGid.AsReg64s.H, s->mGid.AsReg64s.L,
						    SM_LOG_MC_GROUPS_MAX_MEMBERS);
				}

				IB_LOG_INFINI_INFO_FMT(__func__, " ");

				/*
				 * Update delta-suppression snapshot for this group.
				 */
				sm_mc_snapshot_update(snap_idx, &s->mGid, s->num_members,
				    num_not_joined, not_joined_reliable, topology_passcount);
			}
		}
	}

	vs_pool_free(&sm_pool, snaps);
}

void
sm_log_topology(Topology_t * topop)
{

	Node_t *nodep = NULL;
	Node_t *linkednodep = NULL;
	Port_t *portp;
	int i;
	STL_LID lid;

	if (sm_debug == 0) {
		return;
	}

	for_all_nodes(topop, nodep) {
		if (nodep->nodeInfo.NodeType != NI_TYPE_SWITCH)
			continue;

		IB_LOG_INFINI_INFO_FMT(__func__, "Switch Node %s : switch index= %d>>>>>>>>>>",
							   sm_nodeDescString(nodep), nodep->swIdx);

		bitset_info_log(&nodep->activePorts, "activePorts");
		bitset_info_log(&nodep->initPorts, "initPorts");

		for (i = bitset_find_first_one(&nodep->activePorts); i >= 0;
			 i = bitset_find_next_one(&nodep->activePorts, i + 1)) {
			portp = sm_get_port(nodep, i);
			if (!sm_valid_port(portp)) continue;
			if (i == 0) {
				IB_LOG_INFINI_INFO_FMT(__func__,
									   "smport zero (state= %d), base lid= 0x%x", portp->state,
									   portp->portData->lid);
				continue;
			}
			IB_LOG_INFINI_INFO_FMT(__func__, "port index= %d" FMT_PN ": state= %d, nodeno= %d",
								   portp->index, sm_GetLogPortName(portp), portp->state, portp->nodeno);
			if (portp->nodeno > 0) {
				linkednodep = sm_find_node(topop, portp->nodeno);
				if (linkednodep) {
					IB_LOG_INFINI_INFO_FMT(__func__, "connected to node %s port %d",
										   sm_nodeDescString(linkednodep), portp->portno);
				}
			}
		}
		for (lid = 0; lid <= topop->maxLid; lid++) {
			if (nodep->lft[lid] == 0xff)
				continue;
			IB_LOG_INFINI_INFO_FMT(__func__, "lid  0x%x  port %d", lid,
								   nodep->lft[lid]);
		}
		for_all_ports(nodep, portp) {
			if (sm_valid_port(portp) && (portp->state > IB_PORT_DOWN)) {
				IB_LOG_ERROR_FMT(__func__, FMT_STL_PORT " lidsRouted= 0x%x", STL_PORT_PRINTARGS(portp),
								 portp->portData->lidsRouted);
			}
		}
	}
}

uint8_t
sm_isMaster(void)
{
	return (sm_state == SM_STATE_MASTER || sm_state == SM_STATE_DISCOVERING);
}

uint8_t
sm_isReady(void)
{
	return (sm_state == SM_STATE_MASTER || sm_state == SM_STATE_STANDBY);
}

uint8_t
sm_isActive(void)
{
	return (sm_state != SM_STATE_NOTACTIVE);
}

uint8_t
sm_isDeactivated(void)
{
	return (sm_state == SM_STATE_NOTACTIVE && sm_prevState != SM_STATE_NOTACTIVE);
}

uint8_t
sm_isValidDeviceConfigSettings(uint32_t modid, uint32_t device, uint32_t port,
							   uint64_t portGuid)
{
	uint8_t valid = TRUE;

	if (device != sm_config.hca) {
		valid = FALSE;
		IB_LOG_MOD_WARN_FMT(modid, NULL, "Hfi %u does not match SM Hfi %u",
							device, sm_config.hca);
	}

	if (port != sm_config.port) {
		valid = FALSE;
		IB_LOG_MOD_WARN_FMT(modid, NULL, "Port %u does not match SM Port %u",
							port, sm_config.port);
	}

	if (portGuid != 0 && portGuid != sm_config.port_guid) {
		valid = FALSE;
		IB_LOG_MOD_WARN_FMT(modid, NULL,
							"PortGUID " FMT_U64 " does not match SM PortGUID " FMT_U64,
							portGuid, sm_config.port_guid);
	}

	if (!valid)
		IB_LOG_MOD_WARN0(modid,
						 "Configured Device parameters do not match SM Device parameters, using SM parameters");
	return valid;
}

void
sm_getDeviceConfigSettings(uint32_t * device, uint32_t * port, uint64_t * portGuid)
{
	if (device)
		*device = sm_config.hca;

	if (port)
		*port = sm_config.port;

	if (portGuid)
		*portGuid = sm_config.port_guid;
}

uint8_t
sm_isValidMasterConfigSettings(uint32_t modid, int priority, int elevated_priority)
{
	uint8_t valid = TRUE;

	if (priority != sm_config.priority) {
		valid = FALSE;
		IB_LOG_MOD_WARN_FMT(modid, NULL, "Priority %d does not match SM Priority %d",
							priority, sm_config.priority);
	}

	if (elevated_priority != sm_config.elevated_priority) {
		valid = FALSE;
		IB_LOG_MOD_WARN_FMT(modid, NULL,
							"ElevatedPriority %u does not match SM ElevatedPriority %u",
							elevated_priority, sm_config.elevated_priority);
	}

	if (!valid)
		IB_LOG_MOD_WARN0(modid,
						 "Configured parameters do not match SM parameters, using SM parameters");
	return valid;
}

void
sm_getMasterConfigSettings(uint32_t * priority, uint32_t * elevated_priority)
{
	if (priority)
		*priority = sm_config.priority;
	if (elevated_priority)
		*elevated_priority = sm_config.elevated_priority;
}

uint8_t
sm_isValidSubnetSizeConfigSetting(uint32_t modid, uint32_t subnet_size)
{
	uint8_t valid = TRUE;

	if (subnet_size != sm_config.subnet_size) {
		valid = FALSE;
		IB_LOG_MOD_WARN_FMT(modid, NULL, "Subnet Size %u does not match SM Subnet Size %u",
							subnet_size, sm_config.subnet_size);
	}
	return valid;
}

void
sm_getSubnetSizeConfigSetting(uint32_t * subnet_size)
{
	if (subnet_size)
		*subnet_size = sm_config.subnet_size;
}

#ifdef __LINUX__
void
sm_wait_ready(uint32_t modid)
{
	int reported = 0;
	for (;;) {
		if (sm_isReady()) {
			if ( ((sm_state == SM_STATE_MASTER) && (topology_passcount >= 1)) ||
				 (sm_state == SM_STATE_STANDBY) )
				//if master, wait for at least one good sweep
				//if standby, allow pm to come up so that it can send images needed for dbsync
				break;
		}

		if (!reported) {
			IB_LOG_MOD_INFINI_INFO0(modid,
									"Service waiting for SM to go into MASTER/STANDBY state");
			reported = 1;
		}
		// sleep for half a second.
		(void) vs_thread_sleep(VTIMER_1S / 2);
	}
	if (reported) {
		IB_LOG_MOD_INFINI_INFO0(modid, "SM now ready, service starting");
	}
}

uint8_t
sm_isValidCoreDumpConfigSettings(uint32_t modid, const char *limit, const char *dir)
{
	uint8_t valid = TRUE;
	uint64_t sm_rlimit = 0;
	uint64_t rlimit = 0;

	if (0 != vs_getCoreDumpLimit(sm_config.CoreDumpLimit, &sm_rlimit)
		|| 0 != vs_getCoreDumpLimit(limit, &rlimit)) {
		valid = FALSE;
		// unexpected
		IB_LOG_MOD_WARN_FMT(modid, NULL, "Invalid CoreDumpLimit");
	}
	if (sm_rlimit != rlimit) {
		valid = FALSE;
		IB_LOG_MOD_WARN_FMT(modid, NULL, "CoreDumpLimit %s does not match SM CoreDumpLimit %s",
							limit, sm_config.CoreDumpLimit);
	}
	if (sm_rlimit) {
		if (0 != strcmp(dir, sm_config.CoreDumpDir)) {
			valid = FALSE;
			IB_LOG_MOD_WARN_FMT(modid, NULL, "CoreDumpDir %s does not match SM CoreDumpDir %s",
								limit, sm_config.CoreDumpDir);
		}
	}
	if (!valid)
		IB_LOG_MOD_WARN0(modid,
						 "Configured Core Dump parameters do not match SM Core Dump parameters, using SM parameters");

	return valid;
}

uint8_t
sm_isValidLogConfigSettings(uint32_t modid, uint32_t log_level, uint32_t log_mode,
							uint32_t log_masks[VIEO_LAST_MOD_ID + 1], char *logFile,
							char *syslogFacility)
{
	uint8_t valid = TRUE;

	if (log_mode != sm_config.syslog_mode) {
		valid = FALSE;
		IB_LOG_MOD_WARN_FMT(modid, NULL, "LogMode %u does not match SM LogMode %u",
							log_mode, sm_config.syslog_mode);
	}
	// LogLevel will be typical case, only do more detailed check if match
	if (log_level != sm_log_level) {
		valid = FALSE;
		IB_LOG_MOD_WARN_FMT(modid, NULL, "LogLevel %u does not match SM LogLevel %u",
							log_level, sm_log_level);
	} else if (0 != memcmp(&sm_log_masks[0], &log_masks[0], sizeof(sm_log_masks))) {
		int i;

		valid = FALSE;
		for (i = 0; i <= VIEO_LAST_MOD_ID; i++) {
			if (log_masks[i] != sm_log_masks[i])
				IB_LOG_MOD_WARN_FMT(modid, NULL,
									"%s_LogMask 0x%x does not match SM %s_LogMask 0x%x",
									cs_log_get_module_name(i), log_masks[i],
									cs_log_get_module_name(i), sm_log_masks[i]);
		}
	}

	if (logFile && strcmp(sm_config.log_file, logFile) != 0) {
		valid = FALSE;
		IB_LOG_MOD_WARN_FMT(modid, NULL, "LogFile %s does not match SM LogFile %s",
							logFile, sm_config.log_file);
	}

	if (syslogFacility && strcmp(sm_config.syslog_facility, syslogFacility) != 0) {
		valid = FALSE;
		IB_LOG_MOD_WARN_FMT(modid, NULL,
							"SyslogFacility %s does not match SM SyslogFacility %s",
							syslogFacility, sm_config.syslog_facility);
	}

	if (!valid)
		IB_LOG_MOD_WARN0(modid,
						 "Configured log parameters do not match SM log parameters, using SM parameters");

	return valid;
}

void
sm_getLogConfigSettings(uint32_t * logLevel, uint32_t * logMode,
						uint32_t log_masks[VIEO_LAST_MOD_ID + 1], char *logFile,
						char *syslogFacility)
{
	if (logLevel)
		*logLevel = sm_log_level;

	if (logMode)
		*logMode = sm_config.syslog_mode;

	if (log_masks)
		memcpy(log_masks, sm_log_masks, sizeof(sm_log_masks));

	if (logFile)
		StringCopy(logFile, sm_config.log_file, LOGFILE_SIZE);

	if (syslogFacility)
		StringCopy(syslogFacility, sm_config.syslog_facility, STRING_SIZE);
}
#endif

/// Dummy address on stack indicating that CableInfo is not supported; isn't a valid CableInfo_t struct
static char dummy_ciNotSupported;

CableInfo_t *
sm_CableInfo_init(void)
{
	CableInfo_t *retVal;
	if (vs_pool_alloc(&sm_pool, sizeof(CableInfo_t), (void *) &retVal) != VSTATUS_OK) {
		vs_pool_free(&sm_pool, (void *) retVal);
		return NULL;
	}

	memset(retVal, 0, sizeof(CableInfo_t));
	retVal->refcount = 1;
	return retVal;
}

CableInfo_t *
sm_CableInfo_copy(CableInfo_t * ci)
{
	if (ci == (CableInfo_t *) & dummy_ciNotSupported)
		return ci;

	if (!ci || ci->refcount == UINT8_MAX)
		return NULL;

	ci->refcount++;
	return ci;
}

CableInfo_t *
sm_CableInfo_free(CableInfo_t * ci)
{
	if (!ci)
		return NULL;

	// hack; the dummy ci is not a real ci but is treated as one
	if (ci == (CableInfo_t *) & dummy_ciNotSupported)
		return ci;

	if (ci->refcount)
		ci->refcount--;

	if (!ci->refcount) {
		vs_pool_free(&sm_pool, (void *) ci);
		ci = NULL;
	}

	return ci;
}

boolean
sm_Port_t_IsCableInfoSupported(Port_t * port)
{
	return sm_valid_port(port) && port->index > 0 &&
		port->portData->portInfo.PortPhysConfig.s.PortType == STL_PORT_TYPE_STANDARD &&
		port->portData->cableInfo != (CableInfo_t *) & dummy_ciNotSupported;
}

void
sm_Port_t_SetCableInfoSupported(Port_t * port, boolean support)
{
	if (sm_valid_port(port)) {
		if (support && port->portData->cableInfo == (CableInfo_t *) & dummy_ciNotSupported) {
			port->portData->cableInfo = NULL;
		} else if (!support) {
			if (port->portData->cableInfo != NULL
				&& port->portData->cableInfo != (CableInfo_t *) & dummy_ciNotSupported) {
				sm_CableInfo_free(port->portData->cableInfo);
			}
			port->portData->cableInfo = (CableInfo_t *) & dummy_ciNotSupported;
		}
	}
}

// If new_pg is not found in pgp, adds it to pgp, updates length, and set
// index to the index of the new port group and returns 1. 
// If it *is* already found in pgp, index points to the existing group and
// returns 0. If new_pg cannot be added (because length == cap), returns -1.
int
sm_Push_Port_Group(STL_PORTMASK pgp[], STL_PORTMASK new_pg,
				   uint8_t * index, uint8_t * length, uint8_t cap)
{
	int rc = -1;
	uint8_t i;

	for (i = 0; i < *length; i++) {
		if (new_pg == pgp[i])
			break;
	}

	*index = i;
	if (i == *length) {
		// New entry.
		if (*length < cap) {
			*length = i + 1;
			rc = 1;
			pgp[i] = new_pg;
		}						// else... leave rc set to -1.
	} else if (i < *length) {
		// match found.
		rc = 0;
	}

	return rc;
}

// Warning: This assumes the switch has <=64 ports.
STL_PORTMASK
sm_Build_Port_Group(SwitchportToNextGuid_t * ordered_ports, int olen)
{
	int i;
	STL_PORTMASK mask = 0;

	for (i = 0; i < olen; i++) {
		Port_t *pp = ordered_ports[i].portp;
		mask += (1 << ((pp->index) % STL_PORT_MASK_WIDTH));
	}

	return mask;
}

int
smGetDgIdx(DGXmlConfig_t *dg_config, char* dgName)
{
	//loop on all DGs
	//strcmp dgName with dgp->name
	//if found, return index of device group

	int idxToReturn = -1;
	int dgIdx;
	DGConfig_t* dgp;
	int numGroups = dg_config->number_of_dgs;

	for (dgIdx=0; dgIdx<numGroups; ++dgIdx) {
		dgp = dg_config->dg[dgIdx];
		if (strcmp(dgp->name, dgName) == 0) {
			idxToReturn = dgIdx;
			break;
		}
	}

	if (idxToReturn == -1)
		IB_LOG_WARN_FMT(__func__, "DgIdx not found for device group %s", dgName);

	return idxToReturn;
}

boolean
isDgMember(int dgIdx, PortData_t* portDataPtr)
{
	return bitset_test(&portDataPtr->dgMember, dgIdx);
}

boolean convertWildcardedString(char* inStr, char* outStr, RegexBracketParseInfo_t* regexInfo)
{
	//Convert nodeDesc into regular expression syntax
	//replace * with: ([a-z0-9A-Z])*
	//replace ? with: ([a-z0-9A-Z])?
	//if nodeDesc doesn't start with *, insert ^ at front
	//if nodeDesc doesn't end with *, insert $ at the end
	char* starWildCard = "(([_,=.a-z0-9A-Z[:space:]-])*)";
	int lengthStarWildCard = strlen(starWildCard);
	char* quesWildCard = "(([_,=.a-z0-9A-Z[:space:]-])?)";
	int lengthQuesWildCard = strlen(quesWildCard);
	char* bracketSyntax = "([0-9]+)";
	int lengthBracketSyntax = strlen(bracketSyntax);

	boolean isSyntaxValid = TRUE;
	int inStrIdx = 0;
	int outStrIdx = 0;
	int inputLen = strlen(inStr);

	boolean firstBracketValid = TRUE;
	boolean firstTimeThroughLoop = TRUE;

	while (inStrIdx<inputLen) {

		//Enforce rules for first character
		if (inStrIdx == 0) {

			if (inStr[inStrIdx] == '?') {

				//walk buffer to find next non ?..if *, insert ^ (?s will be ignored below when we process the characters)
				boolean breakLoop=FALSE;
				int curIdx = inStrIdx+1;
				while (!breakLoop) {

					if (curIdx < inputLen) {

						if (inStr[curIdx] != '?') {

							if (inStr[inStrIdx] != '*') { 
								//append ^ character
								strcat(&outStr[outStrIdx], "^");
								outStrIdx++;
							}
							breakLoop=TRUE;
						}
						else
							curIdx++;
					}
					else
						breakLoop=TRUE;
				}

			}
			else if (inStr[inStrIdx] != '*') {
				//if first character not '*', append ^ character
				strcat(&outStr[outStrIdx], "^");
				outStrIdx++;
			}

			if (inStr[inStrIdx] == '[') {
				//if first character '[', make sure there is another valid character after the ']'
				//set firstBracketValid to FALSE until we process another valid character
				firstBracketValid = FALSE;
			}
      
		}

		//if not the first time through loop, and we process a valid character, set the firstBracketValid flag to TRUE
		if ( (!firstTimeThroughLoop) && 
			 ((inStr[inStrIdx] != '[') || (inStr[inStrIdx] != ':')) )
			firstBracketValid = TRUE;


		//Process characters
		if (inStr[inStrIdx] == '*') {

			//append starWildCard to outStr
			strcat(&outStr[outStrIdx], starWildCard);
			outStrIdx += lengthStarWildCard;
			regexInfo->totalGroups+=2;

			//look ahead till next non wildcard value.... ignore all '*' or '?'...if next non wildcard is '[', syntax error
			boolean breakLoop=FALSE;
			int curIdx = inStrIdx+1;
			while (!breakLoop) {
				if (curIdx < inputLen) {

					if ( (inStr[curIdx] == '*') || (inStr[curIdx] == '?') ) {
						//increment index past this
						inStrIdx++;
					}
					else if (inStr[curIdx] == '[') {
						isSyntaxValid = FALSE;
						break;
					}
					else
						breakLoop=TRUE;

					curIdx++;
				}
				else
					breakLoop=TRUE;
			}

		}
		else if (inStr[inStrIdx] == '?') {

			boolean skipQues = FALSE;

			//look ahead till next non ? value.... ignore if it is a '*'...if next non wildcard is '[', syntax error
			boolean breakLoop=FALSE;
			int curIdx = inStrIdx+1;
			while (!breakLoop) {

				if (curIdx < inputLen) {

					if (inStr[curIdx] != '?') {

						if (inStr[curIdx] == '*') {
							//increment index past this ?
							skipQues = TRUE;
						}
						else if (inStr[curIdx] == '[') {
							isSyntaxValid = FALSE;
						}

						breakLoop=TRUE;

					}
					else
						curIdx++;
				}
				else
					breakLoop=TRUE;
			}
	  
			if (!skipQues) {
				//append quesWildCard to outStr
				strcat(&outStr[outStrIdx], quesWildCard);
				outStrIdx += lengthQuesWildCard;
				regexInfo->totalGroups+=2;
			}

		}
		else if (inStr[inStrIdx] == '[') {

			boolean isBracketSyntaxValid = processBracketSyntax(&inStr[0], inputLen, &inStrIdx, regexInfo, FALSE);

			if (isBracketSyntaxValid) {
				//append bracketWildCard to outStr
				strcat(&outStr[outStrIdx], bracketSyntax);
				outStrIdx += lengthBracketSyntax;
			}
			else {
				isSyntaxValid = FALSE;
			}

		}
		else if (inStr[inStrIdx] == ':') {
			//:[##-##] must be last in input sequence
			//skip past the ':'
			inStrIdx++;

			//next character has to be '['.....else, error
			if (inStr[inStrIdx] == '[') {
	  
				isSyntaxValid = processBracketSyntax(&inStr[0], inputLen, &inStrIdx, regexInfo, TRUE);

				if (inStrIdx+1 < inputLen)
					isSyntaxValid = FALSE;
			}
			else {
				isSyntaxValid = FALSE;
			}

		}
		//handle '.'
		else if (inStr[inStrIdx] == '.') {
			strcat(&outStr[outStrIdx], "\\");
			outStrIdx++;
			strncpy(&outStr[outStrIdx], &inStr[inStrIdx],1);
			outStrIdx++;
		}
		else { //all other character inputs

			if (isCharValid(inStr[inStrIdx])) {
				//copy the character from the input string and increment outStrIdx
				strncpy(&outStr[outStrIdx], &inStr[inStrIdx],1);
				outStrIdx++;
			}
			else {
				isSyntaxValid = FALSE;
			}

		}

		if (!isSyntaxValid)
			break;

		//Enforce rules for last character
		if (inStrIdx == inputLen-1) { 

			//if not '*', append $
			if (inStr[inStrIdx] != '*') {
				//append $ character
				strcat(&outStr[outStrIdx], "$");
				outStrIdx++;
			}

		}

		//increment input string index
		inStrIdx++;

		firstTimeThroughLoop = FALSE;

	} //end processing input sequence

	//NUL terminate the outStr
	outStr[outStrIdx] = '\0';


	if (!firstBracketValid)
		isSyntaxValid = FALSE;

	return isSyntaxValid;
}


boolean isCharValid(char inChar) {

	boolean isValid = FALSE;

	if ( (inChar >= '0' && inChar  <= '9') ||
		 (inChar >= 'a' && inChar  <= 'z') ||
		 (inChar >= 'A' && inChar  <= 'Z') ||
		 (inChar == '-') ||
		 (inChar == ',') ||
		 (inChar == '=') ||
		 (inChar == '_') ||
		 (inChar == ' ') ||
		 (inChar == '.') ) {
		isValid = TRUE;
	}

	return isValid;
}


boolean processBracketSyntax(char* inputStr, int inputLen, int* curIdxPtr, RegexBracketParseInfo_t* regexInfo, boolean isPortRange) {

	if (!inputStr)
		return FALSE;

	boolean isSyntaxValid = TRUE;
	int maxNumDigits = MAX_DIGITS_TO_PROCESS + 1; //MAX_DIGITS_TO_PROCESS + '\0'

	//increment curIdx past the '['
	int curIdx = *curIdxPtr;
	curIdx++;

	//flow control variables
	boolean parsingNum1 = TRUE;
	boolean countingLeadingZeros = TRUE;

	//will use these to build the regular expression
	int leadingZeroNum1=0, leadingZeroNum2=0;
	int numDigitsNum1=0, numDigitsNum2=0;
	char* num1charPtr = NULL;
	char* num2charPtr = NULL;

	//loop to process the rest of the [##-##] syntax
	int tempNumDigits = 0;
	int tempLeading0s = 0;
	while (curIdx<inputLen) {

		//look for "-" character
		if ( (parsingNum1) && (inputStr[curIdx] == '-') ) {

			//end of 1st number, switch to start parsing the 2nd number
			parsingNum1 = FALSE;
			leadingZeroNum1 = tempLeading0s;
			numDigitsNum1 = tempNumDigits;

			//handle a range that starts with 0
			if ( (numDigitsNum1 == 0) && (leadingZeroNum1==1) ) {
				//set num1charPtr 
				num1charPtr = &inputStr[curIdx-1];

				numDigitsNum1 = 1;
				leadingZeroNum1 = 0;
			}

			//transition to start process 2nd number
			tempLeading0s = 0;
			tempNumDigits = 0;
			curIdx++;
			countingLeadingZeros = TRUE;
		}
		else if ( (!parsingNum1) && (inputStr[curIdx] == ']') ) {
			//end of valid bracket expression
			leadingZeroNum2 = tempLeading0s;
			numDigitsNum2 = tempNumDigits;

			//handle a range that starts with 0
			if ( (numDigitsNum2 == 0) && (leadingZeroNum2==1) ) {
				numDigitsNum2 = 1;
				leadingZeroNum2 = 0;

				//set num2charPtr 
				num2charPtr = &inputStr[curIdx-1];
			}

			//update current index pointer
			*curIdxPtr = curIdx;

			//validate number information to this point
			if ( (numDigitsNum1 <= 0) || 
				 (numDigitsNum2 <= 0) ||
				 (numDigitsNum1>maxNumDigits-1) || 
				 (numDigitsNum2>maxNumDigits-1) ||
				 (numDigitsNum1 > numDigitsNum2) ||
				 ((numDigitsNum1==numDigitsNum2) && (leadingZeroNum1 != leadingZeroNum2)) ) {
				isSyntaxValid = FALSE;
			}

			break;
		}
		else if (inputStr[curIdx] >= '0' &&inputStr[curIdx]  <= '9') {

			//count number of leading 0s
			if ( (inputStr[curIdx] == '0') && (countingLeadingZeros) ) {
				tempLeading0s++;
			}
			else {
				//if first non-zero number
				if (tempNumDigits == 0) {
					countingLeadingZeros = FALSE;

					if (parsingNum1)
						num1charPtr = &inputStr[curIdx];
					else
						num2charPtr = &inputStr[curIdx];
				}

				tempNumDigits++;
			}

			curIdx++;

		}
		else {
			//if any other character, input is invalid
			isSyntaxValid = FALSE;
			break;
		}
	} //end loop through input syntax

	// Sanity check to prevent null pointers from passing into the next section.
	isSyntaxValid = isSyntaxValid && (num1charPtr != NULL) && (num2charPtr != NULL);

	//translate numbers to ints and save them off
	if (isSyntaxValid) {

		//convert 1st number
		int size = numDigitsNum1+1;
		char firstNum[maxNumDigits];
		firstNum[size-1] = '\0';
		strncpy(&firstNum[0], num1charPtr, numDigitsNum1);
		int num1 = atoi(&firstNum[0]);

		//convert 2nd number
		size = numDigitsNum2+1;
		char secondNum[maxNumDigits];
		secondNum[size-1] = '\0';
		strncpy(&secondNum[0], num2charPtr, numDigitsNum2);
		int num2 = atoi(&secondNum[0]);

		//validate num1 isn't larger than num2
		if (num1 > num2)
			isSyntaxValid = FALSE;

		//set regexInfo fields
		regexInfo->totalGroups++;

		if (isPortRange) {
			regexInfo->portRangeDefined = TRUE;
			regexInfo->portNum1 = num1;
			regexInfo->portNum2 = num2;
			regexInfo->lead0sPort1 = leadingZeroNum1;
			regexInfo->lead0sPort2 = leadingZeroNum2;
		}
		else {
			regexInfo->numBracketRangesDefined++;

			int idx = regexInfo->numBracketRangesDefined-1;
			regexInfo->number1[idx] = num1;
			regexInfo->numDigitsNum1[idx] = numDigitsNum1;
			regexInfo->number2[idx] = num2;
			regexInfo->numDigitsNum2[idx] = numDigitsNum2;
			regexInfo->leading0sNum1[idx] = leadingZeroNum1;
			regexInfo->leading0sNum2[idx] = leadingZeroNum2;
			regexInfo->bracketGroupNum[idx] = regexInfo->totalGroups;
		}

	}

	return isSyntaxValid;

}


boolean isNumberInRange(char* number, RegexBracketParseInfo_t* regexInfo, int bracketIdx) {

	boolean isValid = TRUE;
	boolean isInRange = FALSE;

	//local/temp and flow control variables
	int numDigits = 0;
	int numberLeading0s = 0;
	int curIdx = 0;
	int inputLen = strlen(number);

	boolean countingLeadingZeros = TRUE;
	char* charPtr = NULL;

	//convert number from char* to int (count leading 0s)
	while (curIdx<inputLen) {
    
		//verify this index is a valid number
		if (number[curIdx] >= '0' &&number[curIdx]  <= '9') {

			//count number of leading 0s
			if ( (number[curIdx] == '0') && (countingLeadingZeros) )
				numberLeading0s++;
			else {

				if (numDigits == 0) {
					countingLeadingZeros = FALSE;
					charPtr = &number[curIdx];
				}

				numDigits++;
			}

			curIdx++;
		}
		else {
			isValid = FALSE;
			break;
		}
	}

	if (isValid) {
		int maxNumDigits = MAX_DIGITS_TO_PROCESS + 1; //MAX_DIGITS_TO_PROCESS + '\0'
		char numArray[maxNumDigits];

		int size = numDigits+1;
		numArray[size-1] = '\0';
		strncpy(&numArray[0], charPtr, numDigits);
		int numberToEvalute = atoi(&numArray[0]);

		if ( (regexInfo->leading0sNum1[bracketIdx] == 0) && (regexInfo->leading0sNum1[bracketIdx] == 0) && (numberLeading0s == 0) ) {
			//no leading zeros, just do simple comparison
			if ( (numberToEvalute >= regexInfo->number1[bracketIdx]) && (numberToEvalute <= regexInfo->number2[bracketIdx]) )
				isInRange = TRUE;
		}
		else {
			//evaluate leading 0s
			int numToEvalDigitsDiff = numDigits - regexInfo->numDigitsNum1[bracketIdx];
			int num0sToExpect = regexInfo->leading0sNum1[bracketIdx] - numToEvalDigitsDiff;

			if (num0sToExpect == numberLeading0s) {
				//finish evaluation
				if ( (numberToEvalute >= regexInfo->number1[bracketIdx]) && (numberToEvalute <= regexInfo->number2[bracketIdx]) )
					isInRange = TRUE;
			}
		}

	}

	return isInRange;
}


void initializeRegexStruct(RegExp_t* regExprPtr) {

	regExprPtr->isSyntaxValid = FALSE;

	//clear regexString
	memset(regExprPtr->regexString, 0, sizeof(char)*MAX_NODE_DESC_REG_EXPR);

	//initialize RegexBracketParseInfo_t info
	RegexBracketParseInfo_t* regexInfo = &regExprPtr->regexInfo;
	regexInfo->totalGroups = 0;

	//clear port range fields
	regexInfo->portRangeDefined = FALSE;
	regexInfo->portNum1 = 0;
	regexInfo->portNum2 = 0;
	regexInfo->lead0sPort1 = 0;
	regexInfo->lead0sPort2 = 0;

	//clear number range bracket fields
	regexInfo->numBracketRangesDefined = 0;

	int idx;
	for (idx=0; idx<MAX_BRACKETS_SUPPORTED; idx++) {
		regexInfo->number1[idx] = 0;
		regexInfo->number2[idx] = 0;
		regexInfo->leading0sNum1[idx] = 0;
		regexInfo->leading0sNum2[idx] = 0;
		regexInfo->bracketGroupNum[idx] = 0;
	}
}

void printRegexStruct(RegexBracketParseInfo_t* regexInfo) {

	if ( (regexInfo->portRangeDefined == FALSE) && (regexInfo->numBracketRangesDefined == 0) ) {
		printf("Regex Info Struct: No port ranges or brackets defined\n");
	}
	else {
		printf("Regex Info Struct:\n");

		int idx;
		for (idx=0; idx<regexInfo->numBracketRangesDefined; idx++) {
			printf("Bracket Range Info %d:\n", idx);
			printf("             Num1: %d\n", regexInfo->number1[idx]);
			printf("             Num2: %d\n", regexInfo->number2[idx]);
			printf("    Leading0sNum1: %d\n", regexInfo->leading0sNum1[idx]);
			printf("    Leading0sNum1: %d\n", regexInfo->leading0sNum2[idx]);
			printf("         GroupNum: %d\n", regexInfo->bracketGroupNum[idx]);
		}

		if (regexInfo->portRangeDefined == TRUE) {
			printf("Port Range Info:\n");
			printf("         PortNum1: %d\n", regexInfo->portNum1);
			printf("         PortNum2: %d\n", regexInfo->portNum2);
			printf("    Leading0sNum1: %d\n", regexInfo->lead0sPort1);
			printf("    Leading0sNum2: %d\n", regexInfo->lead0sPort2);
		}
	}

}

struct _PortDataVLArb * sm_port_getNewArb(Port_t * portp)
{
	Status_t status;
	if (!sm_valid_port(portp))
		return NULL;

	if (!portp->portData->newArb) {
		status = vs_pool_alloc(&sm_pool, sizeof(struct _PortDataVLArb), (void*)&portp->portData->newArb);
		if (status != VSTATUS_OK) {
			IB_LOG_ERROR_FMT(__func__, "Failed to allocate new VL Arb, status=%d", status);
			return NULL;
		}
	}

	return portp->portData->newArb;
}

void sm_port_releaseNewArb(Port_t * portp)
{
	if (!sm_valid_port(portp) || !portp->portData->newArb)
		return;
	vs_pool_free(&sm_pool, portp->portData->newArb);
	portp->portData->newArb = NULL;
}

boolean sm_config_valid(FMXmlCompositeConfig_t *xml_config, VirtualFabrics_t* newVfPtr, VirtualFabrics_t* oldVfPtr)
{
	boolean configValid = TRUE;
	
	//check that non-changable parameters haven't changed

	if ( (sm_config.disruptive_checksum != xml_config->fm_instance[sm_instance]->sm_config.disruptive_checksum) ||
		 (oldVfPtr->disruptive_checksum != newVfPtr->disruptive_checksum) ) {

		IB_LOG_WARN0("SM: Disruptive checksum mismatch for sm_config_checksum_match(); ignoring reconfigure request");
		//TODO: Improve the level of detail in the printout to give user more information about the checksum failure

		configValid = FALSE;
	}
	else {
		//Possible further validation required for parameters that changed before we apply?
	}

	return configValid;
}

boolean pm_config_valid(FMXmlCompositeConfig_t *xml_config)
{
	boolean configValid = TRUE;

	//check that non-changable parameters haven't changed
	if (pm_config.disruptive_checksum != xml_config->fm_instance[sm_instance]->pm_config.disruptive_checksum) {

		IB_LOG_WARN0("SM: Disruptive checksum mismatch for pm_config_checksum_match(); ignoring reconfigure request");
		//TODO: Improve the level of detail in the printout to give user more information about the checksum failure

		configValid = FALSE;
	}
	else {
		//Possible further validation required for parameters that changed before we apply?
	}

	return configValid;
}


Status_t
sm_enable_port_led(SmMaiHandle_t *fd, Node_t *nodep, Port_t *portp, boolean enabled)
{
	STL_LED_INFO ledInfo;
	Status_t status;
	uint32_t amod;
	Port_t *dstportp = portp;
	SmpAddr_t addr;

	IB_ENTER(__func__, nodep, portp, enabled, 0);

	//Do not send LedInfo to switch port0.
	if((nodep->nodeInfo.NodeType == NI_TYPE_SWITCH)
		&& (portp->index == 0))
		return(VSTATUS_OK);


	memset(&ledInfo, 0, sizeof(STL_LED_INFO));
	ledInfo.u.s.LedMask = portp->portData->portInfo.PortStates.s.LEDEnabled;

	if(enabled == ledInfo.u.s.LedMask) {
		//no set needed, return to avoid sending unneeded MADs
		return VSTATUS_OK;
	}

	amod = portp->index;
	ledInfo.u.s.LedMask = enabled;
	// When Disabling an LED, we assume the port is working correctly, and thus reachable by LR MADs. 
	// When Enabling an LED, the port likely has been removed from routing tables and thus we must use DR MADs

	if(FALSE == enabled) {
		if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {
			Port_t *swportp;
			swportp = sm_get_port(nodep, 0);
			if (!sm_valid_port(swportp)) {
				IB_LOG_WARN_FMT(__func__, "Failed to get Port 0 of Switch " FMT_U64,
								nodep->nodeInfo.NodeGUID);
				return VSTATUS_BAD;
			}
			dstportp = swportp;
		}

		smp_addr_set_stl_lr(sm_topop, sm_lid, dstportp->portData->lid, dstportp, &addr);

		status = SM_Set_LedInfo(fd, (1 << 24) | amod, &addr, &ledInfo,
								(portp->portData->portInfo.M_Key == 0) ? 
								sm_config.mkey : portp->portData->portInfo.M_Key);
	} else {
		SmpAddr_t addr = SMP_ADDR_CREATE_DR(nodep->path);
		status = SM_Set_LedInfo(fd, (1 << 24) | amod, &addr, &ledInfo,
							(portp->portData->portInfo.M_Key == 0) ? 
							sm_config.mkey : portp->portData->portInfo.M_Key);
	}

	if(status != VSTATUS_OK) {
		IB_LOG_WARN_FMT(__func__, "Set(LedInfo) failed. rc: %d ", status);
		IB_EXIT(__func__, status);
		return (status);
	}

	//save LedInfo
	portp->portData->portInfo.PortStates.s.LEDEnabled = ledInfo.u.s.LedMask;
	return VSTATUS_OK;
	IB_EXIT(__func__, nodep);
}


Status_t 
sm_set_linkinit_reason(Node_t *nodep, Port_t *portp, uint8_t initReason)
{
	STL_PORT_INFO portInfo;
	Status_t status;
	uint32_t amod;
	SmpAddr_t addr = SMP_ADDR_CREATE_DR(nodep->path);
	IB_ENTER(__func__, nodep, portp, initReason, 0);


	portInfo = portp->portData->portInfo;
	if(portInfo.s3.LinkInitReason == initReason){
		// local copy of linkInitReason already set, assume port has correct value
		return VSTATUS_OK;
	} 

	//Get(PortInfo) for port may not have occurred yet, so get the latest to make sure
	//we set correctly
	amod = portp->index;

	status = SM_Get_PortInfo(fd_topology, (1 << 24) | amod, &addr, &portInfo);
	if(status != VSTATUS_OK) {
		IB_LOG_WARN_FMT(__func__, "Get(PortInfo) failed. rc: %d", status);
		IB_EXIT(__func__, status);
		return (status);
	}

	// Set the "No change" attributes.
	sm_portinfo_nop_init(&portInfo);

	portInfo.s3.LinkInitReason = initReason;

	status = SM_Set_PortInfo(fd_topology, (1 << 24) | amod, &addr, &portInfo,
		(portp->portData->portInfo.M_Key == 0) ? sm_config.mkey : portp->portData->portInfo.M_Key, NULL);
	if(status != VSTATUS_OK) {
		IB_LOG_WARN_FMT(__func__, "Unable to set LinkInitReason; Set(PortInfo) failed. rc: %d ", status);
		IB_EXIT(__func__, status);
		return (status);
	}

	//save portInfo
	portp->portData->portInfo = portInfo;
	sm_popo_update_port_state(&sm_popo, portp, &portp->portData->portInfo.PortStates);

	return VSTATUS_OK;
	IB_EXIT(__func__, nodep);
}

Status_t
sm_select_path_lids
	( Topology_t *topop
	, Port_t *srcPortp, STL_LID slid
	, Port_t *dstPortp, STL_LID dlid
	, STL_LID *outSrcLids, uint8_t *outSrcLen
	, STL_LID *outDstLids, uint8_t *outDstLen
	)
{
	int i;
	int srcLids, dstLids;


	srcLids = 1 << sm_get_lid_path_bits(topop, srcPortp->portData->lmc);
	dstLids = 1 << sm_get_lid_path_bits(topop, dstPortp->portData->lmc);

	if (slid == STL_LID_PERMISSIVE && dlid == STL_LID_PERMISSIVE) {
		*outSrcLen = srcLids;
		for (i = 0; i < srcLids; ++i)
			outSrcLids[i] = srcPortp->portData->lid + i;
		*outDstLen = dstLids;
		for (i = 0; i < dstLids; ++i)
			outDstLids[i] = dstPortp->portData->lid + i;
	} else if (slid == STL_LID_PERMISSIVE) {
		*outSrcLen = srcLids;
		for (i = 0; i < srcLids; ++i)
			outSrcLids[i] = srcPortp->portData->lid + i;
		*outDstLen = 1;
		outDstLids[0] = dlid;
	} else if (dlid == STL_LID_PERMISSIVE) {
		*outSrcLen = 1;
		outSrcLids[0] = slid;
		*outDstLen = dstLids;
		for (i = 0; i < dstLids; ++i)
			outDstLids[i] = dstPortp->portData->lid + i;
	} else {
		*outSrcLen = 1;
		outSrcLids[0] = slid;
		*outDstLen = 1;
		outDstLids[0] = dlid;
	}

	return VSTATUS_OK;
}


// Mark all links connected to a switch as down
void 
sm_mark_switch_down(Topology_t *topop, Node_t *swnodep)
{
	Port_t *portp;
	for_all_ports(swnodep, portp) {
		sm_mark_link_down(topop, portp);
	}
	return;
}


// Marks both sides of a link down in the topology.
// Does not affect the actual device port state.
//
// Ensures that:
//  - Port_t.state is IB_PORT_DOWN
//  - the port is removed from its node's init and active bitsets
//  - associated counters are decremented
//  - the neighbor, if available, is also marked down
//
#if WORKAROUND_EXCESSIVE_LINK_BOUNCE_ENABLE
void
sm_mark_link_down(Topology_t *topop, Port_t *portp)
{
	uint8_t port_cnt_decr = 0;

	if (!portp) return;

	if (portp->state > IB_PORT_DOWN) {
		portp->state = IB_PORT_DOWN;
		if (portp->portData) {
			Node_t * nodep = portp->portData->nodePtr;
			DEBUG_ASSERT(nodep);
			if (sm_debug)
				IB_LOG_INFINI_INFO_FMT(__func__, 
					"marking node %s nodeGuid "FMT_U64" port %u down",
					sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID, portp->index);
			if (bitset_test(&nodep->activePorts, portp->index)) {
				bitset_clear(&nodep->activePorts, portp->index);
				DECR_PORT_COUNT(topop, nodep);
				port_cnt_decr = 1;
			}
			if (bitset_test(&nodep->initPorts, portp->index)) {
				bitset_clear(&nodep->initPorts, portp->index);
				nodep->portsInInit = nodep->portsInInit ? nodep->portsInInit - 1 : 0;
			}

			if (!port_cnt_decr) {
				TRACE_PORT_STATE(nodep, portp);
			}
		} else {
			TRACE_PORT_STATE(NULL, portp);
		}
	}

	port_cnt_decr = 0;

	Port_t *nportp = sm_find_port(topop, portp->nodeno, portp->portno);
	if (nportp && nportp->state > IB_PORT_DOWN) {
		nportp->state = IB_PORT_DOWN;
		if (nportp->portData) {
			Node_t * nnodep = nportp->portData->nodePtr;
			DEBUG_ASSERT(nnodep);
			if (sm_debug)
				IB_LOG_INFINI_INFO_FMT(__func__, 
					"marking node %s nodeGuid "FMT_U64" port %u down",
					sm_nodeDescString(nnodep), nnodep->nodeInfo.NodeGUID, nportp->index);
			if (bitset_test(&nnodep->activePorts, nportp->index)) {
				bitset_clear(&nnodep->activePorts, nportp->index);
				DECR_PORT_COUNT(topop, nnodep);
				port_cnt_decr = 1;
			}
			if (bitset_test(&nnodep->initPorts, nportp->index)) {
				bitset_clear(&nnodep->initPorts, nportp->index);
				nnodep->portsInInit = nnodep->portsInInit ? nnodep->portsInInit - 1 : 0;
			}

			if (!port_cnt_decr) {
				TRACE_PORT_STATE(nnodep, nportp);
			}
		} else {
			TRACE_PORT_STATE(NULL, nportp);
		}
	}
}
#else
void
sm_mark_link_down(Topology_t *topop, Port_t *portp)
{
	if (!portp) return;

	if (portp->state > IB_PORT_DOWN) {
		portp->state = IB_PORT_DOWN;
		if (portp->portData) {
			Node_t * nodep = portp->portData->nodePtr;
			DEBUG_ASSERT(nodep);
			if (sm_debug)
				IB_LOG_INFINI_INFO_FMT(__func__, 
					"marking node %s nodeGuid "FMT_U64" port %u down",
					sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID, portp->index);
			if (bitset_test(&nodep->activePorts, portp->index)) {
				bitset_clear(&nodep->activePorts, portp->index);
				DECR_PORT_COUNT(topop, nodep);
			}
			if (bitset_test(&nodep->initPorts, portp->index)) {
				bitset_clear(&nodep->initPorts, portp->index);
				nodep->portsInInit = nodep->portsInInit ? nodep->portsInInit - 1 : 0;
			}
		}
	}
		
	Port_t *nportp = sm_find_port(topop, portp->nodeno, portp->portno);
	if (nportp && nportp->state > IB_PORT_DOWN) {
		nportp->state = IB_PORT_DOWN;
		if (nportp->portData) {
			Node_t * nnodep = nportp->portData->nodePtr;
			DEBUG_ASSERT(nnodep);
			if (sm_debug)
				IB_LOG_INFINI_INFO_FMT(__func__, 
					"marking node %s nodeGuid "FMT_U64" port %u down",
					sm_nodeDescString(nnodep), nnodep->nodeInfo.NodeGUID, nportp->index);
			if (bitset_test(&nnodep->activePorts, nportp->index)) {
				bitset_clear(&nnodep->activePorts, nportp->index);
				DECR_PORT_COUNT(topop, nnodep);
			}
			if (bitset_test(&nnodep->initPorts, nportp->index)) {
				bitset_clear(&nnodep->initPorts, nportp->index);
				nnodep->portsInInit = nnodep->portsInInit ? nnodep->portsInInit - 1 : 0;
			}
		}
	}
}
#endif /* WORKAROUND_EXCESSIVE_LINK_BOUNCE_ENABLE */

void
sm_copyPortDataSCSCMap(Port_t *sportp, Port_t *dportp, int extended) {
	LIST_ITEM *p;
	PortDataSCSCMapPortMask *pSCSC, *pSCSC2;
	Status_t status;

	if (!sportp || !sportp->portData || !dportp || !dportp->portData)
		return;

	for (p = QListHead(&sportp->portData->scscMapInfo.scscMapList[extended]); p != NULL;
		p = QListNext(&sportp->portData->scscMapInfo.scscMapList[extended], p)) {
		pSCSC = (PortDataSCSCMapPortMask *)QListObj(p);

		status = vs_pool_alloc(&sm_pool, sizeof(PortDataSCSCMapPortMask), (void *)&pSCSC2);
		if (status != FSUCCESS) {
			IB_LOG_ERRORRC("Unable to allocate portMask memory rc: ", status);
			return;
		}

		ListItemInitState(&pSCSC2->SCSCMapItem);
		QListSetObj(&pSCSC2->SCSCMapItem, pSCSC2);

		status = vs_pool_alloc(&sm_pool, sizeof(STL_SCSCMAP), (void *)&pSCSC2->SCSCMap);
		if (status != FSUCCESS) {
			//memory error
			IB_LOG_ERRORRC("Unable to allocate SCSCMap memory rc: ", status);
			return;
		}
		QListInsertTail(&dportp->portData->scscMapInfo.scscMapList[extended], &pSCSC2->SCSCMapItem);

		memcpy(pSCSC2->SCSCMap, pSCSC->SCSCMap, sizeof(STL_SCSCMAP));
		memcpy(&pSCSC2->outports, &pSCSC->outports, sizeof(STL_PORTMASK) * STL_MAX_PORTMASK);
	}
}

// if a matching SCSC table already exists, add egress to its port mask
// otherwise, create a new entry in the scscmap list for this table
void
sm_addPortDataSCSCMap(Port_t *portp, uint8_t outport,  int extended, const STL_SCSCMAP *pSCSC) {
	LIST_ITEM *p;
	PortDataSCSCMapPortMask *pSCSC2;
	PortDataSCSCMapPortMask *pEmptySCSC2 = NULL;
	int entryFound = 0;
	Status_t status;

	if (!portp || !portp->portData)
		return;

	for (p = QListHead(&portp->portData->scscMapInfo.scscMapList[extended]); p != NULL;
		p = QListNext(&portp->portData->scscMapInfo.scscMapList[extended], p)) {
		pSCSC2 = (PortDataSCSCMapPortMask *)QListObj(p);
		if (!memcmp(pSCSC2->SCSCMap, pSCSC, sizeof(STL_SCSCMAP))) {
			StlAddPortToPortMask(pSCSC2->outports, outport);
			entryFound = 1;
		} else if (StlIsPortInPortMask(pSCSC2->outports, outport)) {
			// the maps don't match but the port does, remove & replace with new map
			StlClearPortInPortMask(pSCSC2->outports, outport);
			if (StlNumPortsSetInPortMask(pSCSC2->outports, portp->portData->nodePtr->nodeInfo.NumPorts) == 0) {
				pEmptySCSC2 = pSCSC2;
			}
		}
	}

	if (entryFound) {
		if (pEmptySCSC2) {
			QListRemoveItem(&portp->portData->scscMapInfo.scscMapList[extended], &pEmptySCSC2->SCSCMapItem);
		}
		return;
	}

	pSCSC2 = pEmptySCSC2;
	if (!pSCSC2) {
		// never found matching map, create new one
		status = vs_pool_alloc(&sm_pool, sizeof(PortDataSCSCMapPortMask), (void *)&pSCSC2);
		if (status != FSUCCESS) {
			// memory error
			IB_LOG_ERRORRC("Unable to allocate portMask memory rc: ", status); 
			return;
		}

		ListItemInitState(&pSCSC2->SCSCMapItem);
		QListSetObj(&pSCSC2->SCSCMapItem, pSCSC2);

		status = vs_pool_alloc(&sm_pool, sizeof(STL_SCSCMAP), (void *)&pSCSC2->SCSCMap);
		if (status != FSUCCESS) {
			// memory error
			IB_LOG_ERRORRC("Unable to allocate SCSCMap memory rc: ", status);
			return;
		}
		if (((QUICK_LIST*)&portp->portData->scscMapInfo.scscMapList[extended])->m_Head.pPrevItem) {
			QListInsertTail(&portp->portData->scscMapInfo.scscMapList[extended], &pSCSC2->SCSCMapItem);
		} else {
			IB_LOG_WARN_FMT(__func__, "Failed to add SCSCMap to node %s " FMT_STL_PORT,
				sm_nodeDescString(portp->portData->nodePtr), STL_PORT_PRINTARGS(portp));
			return;
		}
	}
	memcpy(pSCSC2->SCSCMap, pSCSC, sizeof(STL_SCSCMAP));
	StlAddPortToPortMask(pSCSC2->outports, outport);
}

STL_SCSCMAP*
sm_lookupPortDataSCSCMap(Port_t *portp, uint8_t outport, int extended) {
	LIST_ITEM *p;
	PortDataSCSCMapPortMask *pSCSC;

	if (!portp || !portp->portData) {
		return NULL;
	}

	for (p = QListHead(&portp->portData->scscMapInfo.scscMapList[extended]); p != NULL;
		p = QListNext(&portp->portData->scscMapInfo.scscMapList[extended], p)) {
		pSCSC = (PortDataSCSCMapPortMask *)QListObj(p);

		if (StlIsPortInPortMask(pSCSC->outports, outport))
			return (pSCSC->SCSCMap);
	}
	return NULL;
}

STL_SIT_SCVLTMAP*
sm_lookupPortDataSitSCVLTMap(Port_t *portp, uint8_t outport) {
	LIST_ITEM *p;
	PortDataSitSCVLTMapPortMask *pSitSCVLTMap;

	if (!portp || !portp->portData) {
		return NULL;
	}

	for (p = QListHead(&portp->portData->sitScVltMapInfo.sitScVltMapList); p != NULL;
		p = QListNext(&portp->portData->sitScVltMapInfo.sitScVltMapList, p)) {
		pSitSCVLTMap = (PortDataSitSCVLTMapPortMask *)QListObj(p);

		if (StlIsPortInPortMask(pSitSCVLTMap->outports, outport))
			return (pSitSCVLTMap->SitSCVLTMap);
	}
	return NULL;
}

void
sm_copyPortDataSitSCVLTMap(Port_t *sportp, Port_t *dportp) {
	LIST_ITEM *p;
	PortDataSitSCVLTMapPortMask *pSitSCVLTMap, *pSitSCVLTMap2;
	Status_t status;

	if (!sportp || !sportp->portData || !dportp || !dportp->portData)
		return;

	for (p = QListHead(&sportp->portData->sitScVltMapInfo.sitScVltMapList); p != NULL;
		p = QListNext(&sportp->portData->sitScVltMapInfo.sitScVltMapList, p)) {
		pSitSCVLTMap = (PortDataSitSCVLTMapPortMask *)QListObj(p);

		status = vs_pool_alloc(&sm_pool, sizeof(PortDataSitSCVLTMapPortMask), (void *)&pSitSCVLTMap2);
		if (status != FSUCCESS) {
			IB_LOG_ERRORRC("Unable to allocate portMask memory rc: ", status);
			return;
		}

		ListItemInitState(&pSitSCVLTMap2->SitSCVLTMapItem);
		QListSetObj(&pSitSCVLTMap2->SitSCVLTMapItem, pSitSCVLTMap2);

		status = vs_pool_alloc(&sm_pool, sizeof(STL_SIT_SCVLTMAP), (void *)&pSitSCVLTMap2->SitSCVLTMap);
		if (status != FSUCCESS) {
			// memory error
			IB_LOG_ERRORRC("Unable to allocate SitSCVLTMap memory rc: ", status);
			return;
		}
		QListInsertTail(&dportp->portData->sitScVltMapInfo.sitScVltMapList, &pSitSCVLTMap2->SitSCVLTMapItem);

		memcpy(pSitSCVLTMap2->SitSCVLTMap, pSitSCVLTMap->SitSCVLTMap, sizeof(STL_SIT_SCVLTMAP));
		memcpy(&pSitSCVLTMap2->outports, &pSitSCVLTMap->outports, sizeof(STL_PORTMASK) * STL_MAX_PORTMASK);
	}
}

// if a matching SC Mapping table already exists, add egress to its port mask
// otherwise, create a new entry in the scscmap list for this table
void
sm_addPortDataSitSCVLTMap(Port_t *portp, uint8_t outport, const STL_SIT_SCVLTMAP *pSitSCVLTMap) {
	LIST_ITEM *p;
	PortDataSitSCVLTMapPortMask *pSitSCVLTMap2;
	PortDataSitSCVLTMapPortMask *pEmptySitSCVLTMap2 = NULL;
	int entryFound = 0;
	Status_t status;

	if (!portp || !portp->portData)
		return;

	for (p = QListHead(&portp->portData->sitScVltMapInfo.sitScVltMapList); p != NULL;
		p = QListNext(&portp->portData->sitScVltMapInfo.sitScVltMapList, p)) {
		pSitSCVLTMap2 = (PortDataSitSCVLTMapPortMask *)QListObj(p);
		if (!memcmp(pSitSCVLTMap2->SitSCVLTMap, pSitSCVLTMap, sizeof(STL_SIT_SCVLTMAP))) {
			StlAddPortToPortMask(pSitSCVLTMap2->outports, outport);
			entryFound = 1;
		} else if (StlIsPortInPortMask(pSitSCVLTMap2->outports, outport)) {
			// the maps don't match but the port does, remove & replace with new map
			StlClearPortInPortMask(pSitSCVLTMap2->outports, outport);
			if (StlNumPortsSetInPortMask(pSitSCVLTMap2->outports, portp->portData->nodePtr->nodeInfo.NumPorts) == 0) {
				pEmptySitSCVLTMap2 = pSitSCVLTMap2;
			}
		}
	}

	if (entryFound) {
		if (pEmptySitSCVLTMap2) {
			QListRemoveItem(&portp->portData->sitScVltMapInfo.sitScVltMapList, &pEmptySitSCVLTMap2->SitSCVLTMapItem);
		}
		return;
	}

	pSitSCVLTMap2 = pEmptySitSCVLTMap2;
	if (!pSitSCVLTMap2) {
		// never found matching map, create new one
		status = vs_pool_alloc(&sm_pool, sizeof(PortDataSitSCVLTMapPortMask), (void *)&pSitSCVLTMap2);
		if (status != FSUCCESS) {
			// memory error
			IB_LOG_ERRORRC("Unable to allocate portMask memory rc: ", status); 
			return;
		}

		ListItemInitState(&pSitSCVLTMap2->SitSCVLTMapItem);
		QListSetObj(&pSitSCVLTMap2->SitSCVLTMapItem, pSitSCVLTMap2);

		status = vs_pool_alloc(&sm_pool, sizeof(STL_SIT_SCVLTMAP), (void *)&pSitSCVLTMap2->SitSCVLTMap);
		if (status != FSUCCESS) {
			// memory error
			IB_LOG_ERRORRC("Unable to allocate SitSCVLTMap memory rc: ", status);
			return;
		}
		QListInsertTail(&portp->portData->sitScVltMapInfo.sitScVltMapList, &pSitSCVLTMap2->SitSCVLTMapItem);
	}
	memcpy(pSitSCVLTMap2->SitSCVLTMap, pSitSCVLTMap, sizeof(STL_SIT_SCVLTMAP));
	StlAddPortToPortMask(pSitSCVLTMap2->outports, outport);
}

void sm_process_switch_upward_ISL_count(Topology_t *topop, Node_t *switchp) {
    int32_t nodeIndexes[MAX_STL_PORTS];
    int p, i, j;
    for (i = 0; i < MAX_STL_PORTS; i++) {
        nodeIndexes[i] = -1;
    }


    // TODO: optimize the following code block
    switchp->connectedHfiCount = 0;
    for (p = bitset_find_first_one(&switchp->upLinks); p >= 0; p = bitset_find_next_one(&switchp->upLinks, p + 1)) {
        Port_t *pPort = sm_find_port(topop, switchp->index, p);
        if (!sm_valid_port(pPort) || pPort->state <= IB_PORT_DOWN)
            nodeIndexes[p] = -1;
        else {
            Node_t *neighborNode = sm_find_node(topop, pPort->nodeno);
            if (neighborNode->nodeInfo.NodeType == NI_TYPE_SWITCH) {
                nodeIndexes[p] = neighborNode->index;
            } else {
                nodeIndexes[p] = -1;
                switchp->connectedHfiCount++;
            }
        }
    }


    for (p = bitset_find_first_one(&switchp->downLinks); p >= 0; p = bitset_find_next_one(&switchp->downLinks, p + 1)) {
        Port_t *pPort = sm_find_port(topop, switchp->index, p);
        if (!sm_valid_port(pPort) || pPort->state <= IB_PORT_DOWN) 
            continue;
        else {
            Node_t *neighborNode = sm_find_node(topop, pPort->nodeno);
            if (neighborNode->nodeInfo.NodeType != NI_TYPE_SWITCH) {
                switchp->connectedHfiCount++;
            }            
        }
    }


    switchp->multipleUpwardIslExists = 0;
    for (i = 0; i < MAX_STL_PORTS; i++) {
        if (nodeIndexes[i] == -1) {
            continue;
        }
        for (j = i + 1; j < MAX_STL_PORTS; j++) {
            if (nodeIndexes[j] == -1) {
                continue;
            }
            if (nodeIndexes[i] == nodeIndexes[j]) {
                switchp->multipleUpwardIslExists = 1;
                break;
            }
        }
    }
}


