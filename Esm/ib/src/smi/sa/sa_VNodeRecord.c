/* BEGIN_ICS_COPYRIGHT5 ****************************************

Copyright (c) 2026, Cornelis Networks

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

** END_ICS_COPYRIGHT5   ****************************************/

/* [ICS VERSION STRING: unknown] */

//===========================================================================//
//
// FILE NAME
//    sa_VNodeRecord.c
//
// DESCRIPTION
//    This file contains the routines to process the SA requests for
//    records of the VNodeRecord type.
//
//===========================================================================//

#include "os_g.h"
#include "ib_mad.h"
#include "ib_sa.h"
#include "iba/stl_sa_priv.h"
#include "ib_status.h"
#include "cs_g.h"
#include "mai_g.h"
#include "sm_counters.h"
#include "sm_l.h"
#include "sa_l.h"

static Status_t sa_VNodeRecord_GetTable(Mai_t *, uint32_t *);

Status_t
sa_VNodeRecord(Mai_t *maip, sa_cntxt_t *sa_cntxt)
{
	uint32_t records, recordLength;
	uint16_t attribOffset;
	Status_t status;

	IB_ENTER("sa_VNodeRecord", maip, 0, 0, 0);

	records = 0;

	if (maip->base.method == SA_CM_GET) {
		INCREMENT_COUNTER(smCounterSaRxGetVNodeRecord);
	} else if (maip->base.method == SA_CM_GETTABLE) {
		INCREMENT_COUNTER(smCounterSaRxGetTblVNodeRecord);
	} else {
		maip->base.status = MAD_STATUS_BAD_METHOD;
		IB_LOG_WARN_FMT(__func__, "invalid Method: %s (%u)",
			cs_getMethodText(maip->base.method), maip->base.method);
		(void)sa_send_reply(maip, sa_cntxt);
		IB_EXIT(__func__, VSTATUS_OK);
		return VSTATUS_OK;
	}

	if (maip->base.bversion == STL_BASE_VERSION && maip->base.cversion == STL_SA_CLASS_VERSION) {
		recordLength = sizeof(STL_VNODE_RECORD);
		(void)sa_VNodeRecord_GetTable(maip, &records);
	} else {
		maip->base.status = MAD_STATUS_BAD_CLASS;
		IB_LOG_WARN_FMT(__func__, "invalid Base and/or Class Versions: Base %u, Class %u",
			maip->base.bversion, maip->base.cversion);
		(void)sa_send_reply(maip, sa_cntxt);
		IB_EXIT(__func__, VSTATUS_OK);
		return VSTATUS_OK;
	}

	if (maip->base.status != MAD_STATUS_OK) {
		records = 0;
	} else if (records == 0) {
		maip->base.status = MAD_STATUS_SA_NO_RECORDS;
	} else if ((maip->base.method == SA_CM_GET) && (records != 1)) {
		IB_LOG_WARN("sa_VNodeRecord: too many records for SA_CM_GET:", records);
		records = 0;
		maip->base.status = MAD_STATUS_SA_TOO_MANY_RECS;
	}

	attribOffset = recordLength + Calculate_Padding(recordLength);
	sa_cntxt->attribLen = attribOffset;
	status = sa_cntxt_data(sa_cntxt, sa_data, records * attribOffset);
	if (status != VSTATUS_OK) {
		// Response buffer allocation failed: sa_cntxt->data is NULL and len is 0,
		// so without this the requester would get a status-OK, zero-record reply.
		IB_LOG_ERROR_FMT(__func__, "Unable to allocate response data (%u records): %u",
			(unsigned int)records, (unsigned int)status);
		maip->base.status = MAD_STATUS_SA_NO_RESOURCES;
	}
	(void)sa_send_reply(maip, sa_cntxt);

	IB_EXIT("sa_VNodeRecord", VSTATUS_OK);
	return VSTATUS_OK;
}

static Status_t
sa_VNodeRecord_GetTable(Mai_t *maip, uint32_t *records)
{
	uint8_t *data;
	uint32_t bytes;
	uint16_t v;
	Node_t *nodep;
	Port_t *portp;
	Port_t *reqPortp;
	VPort_t *reqVp = NULL;
	boolean fullAdmin;
	PortData_t *pd;
	VPort_t *vp;
	STL_SA_MAD samad;
	STL_VNODE_RECORD record;
	Status_t status = VSTATUS_OK;

	IB_ENTER("sa_VNodeRecord_GetTable", maip, *records, 0, 0);

	*records = 0;
	data = sa_data;
	bytes = Calculate_Padding(sizeof(STL_VNODE_RECORD));

	if (maip->datasize - sizeof(STL_SA_MAD_HEADER) < sizeof(STL_VNODE_RECORD)) {
		IB_LOG_ERROR0("sa_VNodeRecord_GetTable: invalid MAD length");
		maip->base.status = MAD_STATUS_SA_REQ_INVALID;
		IB_EXIT("sa_VNodeRecord_GetTable", MAD_STATUS_SA_REQ_INVALID);
		return MAD_STATUS_SA_REQ_INVALID;
	}

	BSWAPCOPY_STL_SA_MAD((STL_SA_MAD *)maip->data, &samad, sizeof(STL_VNODE_RECORD));

	status = sa_create_template_mask(maip->base.aid, samad.header.mask);
	if (status != VSTATUS_OK) {
		IB_EXIT("sa_VNodeRecord_GetTable", status);
		return status;
	}

	(void)vs_rdlock(&old_topology_lock);
	/* A18.5: the requester may be a VPort that owns its own LID, so use the
	 * VPort-aware resolver; only the physical anchor port is needed here. */
	reqPortp = sm_find_port_lid_ex(&old_topology, maip->addrInfo.slid, 1, &reqVp);
	if (reqPortp == NULL) {
		maip->base.status = activateInProgress ? MAD_STATUS_BUSY : MAD_STATUS_SA_REQ_INVALID;
		goto done;
	}
	/* CA18-17: records of other tenants are limited by requester-vs-target
	 * P_Key isolation; the default FM P_Key (full admin) is not filtered. */
	fullAdmin = (maip->addrInfo.pkey == STL_DEFAULT_FM_PKEY);

	for_all_nodes(&old_topology, nodep) {
		for_all_physical_ports(nodep, portp) {
			if (!sm_valid_port(portp) || portp->state <= IB_PORT_DOWN) {
				continue;
			}

			pd = portp->portData;
			if (!pd || !pd->virtualizationEnabled || !pd->vports || pd->numVPorts == 0) {
				continue;
			}

			/* Ordering contract relied on by opareport (Topology/sweep.c
			 * GetAllVirtualization): each physical port's records must be
			 * contiguous and start with VPortIndex 0 (whose VPortLID equals
			 * the physical port's LID), or a client grouping records by SA
			 * emission order could misattribute VPorts to the wrong port. */
			if (!pd->vports[0].guidValid) {
				continue;
			}

			for (v = 0; v < pd->numVPorts; v++) {
				vp = &pd->vports[v];
				if (!vp->guidValid) {
					continue;
				}
				/* A VPort other than VPort0 without an assigned LID (LID assignment
				 * failed) is not addressable; do not publish it as a LID 0 record. */
				if (vp->vportIndex != 0 && vp->lid == STL_LID_RESERVED) {
					continue;
				}

				/* VPort0 is the physical port; compare it through the physical table. */
				if (!sa_VPortRecordVisible(fullAdmin, reqPortp, reqVp, portp,
						vp->vportIndex == 0 ? NULL : vp))
					continue;

				if ((status = sa_check_len(data, sizeof(STL_VNODE_RECORD), bytes)) != VSTATUS_OK) {
					maip->base.status = MAD_STATUS_SA_NO_RESOURCES;
					IB_LOG_ERROR_FMT(__func__, "Reached size limit at %d records", *records);
					goto done;
				}

				memset(&record, 0, sizeof(record));
				/* A18.5.3 keys this record by the VPort's PortGUID, not VNode NodeGUID. */
				record.RID.VPortGUID = vp->vnodeInfo.PortGUID;
				record.RID.VPortLID = vp->lid;
				record.RID.VPortIndex = vp->vportIndex;
				record.VNodeInfo = vp->vnodeInfo;
				record.VNodeDescription = vp->vnodeDesc;
				BSWAPCOPY_STL_VNODE_RECORD(&record, (STL_VNODE_RECORD *)data);
				(void)sa_template_test_mask(samad.header.mask, samad.data, &data,
					sizeof(STL_VNODE_RECORD), bytes, records);
			}
		}
	}

done:
	(void)vs_rwunlock(&old_topology_lock);

	IB_EXIT("sa_VNodeRecord_GetTable", status);
	return status;
}
