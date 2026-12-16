/* BEGIN_ICS_COPYRIGHT5 ****************************************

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

** END_ICS_COPYRIGHT5   ****************************************/

/* [ICS VERSION STRING: unknown] */

//===========================================================================//
//	
// FILE NAME
//    sa_HFTableRecord.c
//
// DESCRIPTION
//    This file contains the routines to process the SA requests for
//    records of the HFTableRecord type.
//
// DATA STRUCTURES
//    None
//
// FUNCTIONS
//    sa_HFTableRecord
//    sa_HFTControlRecord
//    sa_HFTableSelectRecord
//    sa_HFTableControlRecord
//    sa_HFTOverrideRecord
//
//===========================================================================//


#include "os_g.h"
#include "ib_mad.h"
#include "ib_sa.h"
#include "ib_status.h"
#include "cs_g.h"
#include "mai_g.h"
#include "sm_counters.h"
#include "sm_l.h"
#include "sa_l.h"

Status_t	sa_HFTableRecord_GetTable(Mai_t *, uint32_t *);
Status_t	sa_HFTControlRecord_GetTable(Mai_t *, uint32_t *);
Status_t	sa_HFTableSelectRecord_GetTable(Mai_t *, uint32_t *);
Status_t	sa_HFTableControlRecord_GetTable(Mai_t *, uint32_t *);
Status_t	sa_HFTOverrideRecord_GetTable(Mai_t *, uint32_t *);
Status_t	sa_HFTBcamOverrideRecord_GetTable(Mai_t *, uint32_t *);


Status_t
sa_HFTableRecord(Mai_t *maip, sa_cntxt_t* sa_cntxt ) {
	uint32_t	records;
	uint16_t	attribOffset;

	IB_ENTER("sa_HFTableRecord", maip, 0, 0, 0);

//
//	Assume failure.
//
	records = 0;

	// Check Method
	if (maip->base.method == SA_CM_GET) {
		INCREMENT_COUNTER(smCounterSaRxGetHftRecord);
	} else if (maip->base.method == SA_CM_GETTABLE) {
		INCREMENT_COUNTER(smCounterSaRxGetTblHftRecord);
	} else {
		maip->base.status = MAD_STATUS_BAD_METHOD;
		IB_LOG_WARN_FMT(__func__, "invalid Method: %s (%u)",
			cs_getMethodText(maip->base.method), maip->base.method);
		(void)sa_send_reply(maip, sa_cntxt);
		IB_EXIT(__func__, VSTATUS_OK);
		return VSTATUS_OK;
	}
	// Check Base and Class Version
	if (maip->base.bversion == STL_BASE_VERSION && maip->base.cversion == STL_SA_CLASS_VERSION) {
		(void)sa_HFTableRecord_GetTable(maip, &records);
	} else {
		// Generate an error response and return.
		maip->base.status = MAD_STATUS_BAD_CLASS;
		IB_LOG_WARN_FMT(__func__, "invalid Base and/or Class Versions: Base %u, Class %u",
			maip->base.bversion, maip->base.cversion);
		(void)sa_send_reply(maip, sa_cntxt);
		IB_EXIT(__func__, VSTATUS_OK);
		return VSTATUS_OK;
	}

	attribOffset = Calculate_Padding(sizeof(STL_HIERARCHICAL_FORWARDING_TABLE_RECORD)) + sizeof(STL_HIERARCHICAL_FORWARDING_TABLE_RECORD);
//
//	Determine reply status
//

	if (maip->base.status != MAD_STATUS_OK) {
		records = 0;
	} else if (records == 0) {
		maip->base.status = MAD_STATUS_SA_NO_RECORDS;
	} else if ((maip->base.method == SA_CM_GET) && (records != 1)) {
        IB_LOG_WARN("sa_HFTableRecord: too many records for SA_CM_GET:", records);
        records = 0;
		maip->base.status = MAD_STATUS_SA_TOO_MANY_RECS;
	}

    sa_cntxt->attribLen = attribOffset;
	sa_cntxt_data( sa_cntxt, sa_data, records * attribOffset );
	(void)sa_send_reply(maip, sa_cntxt );

	IB_EXIT("sa_HFTableRecord", VSTATUS_OK);
	return(VSTATUS_OK);
}

Status_t
sa_HFTControlRecord(Mai_t *maip, sa_cntxt_t* sa_cntxt ) {
	uint32_t	records;
	uint16_t	attribOffset;

	IB_ENTER("sa_HFTControlRecord", maip, 0, 0, 0);

//
//	Assume failure.
//
	records = 0;

	// Check Method
	if (maip->base.method == SA_CM_GET) {
		INCREMENT_COUNTER(smCounterSaRxGetHftControlRecord);
	} else if (maip->base.method == SA_CM_GETTABLE) {
		INCREMENT_COUNTER(smCounterSaRxGetTblHftControlRecord);
	} else {
		maip->base.status = MAD_STATUS_BAD_METHOD;
		IB_LOG_WARN_FMT(__func__, "invalid Method: %s (%u)",
			cs_getMethodText(maip->base.method), maip->base.method);
		(void)sa_send_reply(maip, sa_cntxt);
		IB_EXIT(__func__, VSTATUS_OK);
		return VSTATUS_OK;
	}
	// Check Base and Class Version
	if (maip->base.bversion == STL_BASE_VERSION && maip->base.cversion == STL_SA_CLASS_VERSION) {
		(void)sa_HFTControlRecord_GetTable(maip, &records);
	} else {
		// Generate an error response and return.
		maip->base.status = MAD_STATUS_BAD_CLASS;
		IB_LOG_WARN_FMT(__func__, "invalid Base and/or Class Versions: Base %u, Class %u",
			maip->base.bversion, maip->base.cversion);
		(void)sa_send_reply(maip, sa_cntxt);
		IB_EXIT(__func__, VSTATUS_OK);
		return VSTATUS_OK;
	}

	attribOffset = Calculate_Padding(sizeof(STL_HIERARCHICAL_CONTROL_RECORD)) + sizeof(STL_HIERARCHICAL_CONTROL_RECORD);

//
//	Determine reply status
//
	if (maip->base.status != MAD_STATUS_OK) {
		records = 0;
	} else if (records == 0) {
		maip->base.status = MAD_STATUS_SA_NO_RECORDS;
	} else if ((maip->base.method == SA_CM_GET) && (records != 1)) {
        IB_LOG_WARN("sa_HFTControlRecord: too many records for SA_CM_GET:", records);
        records = 0;
		maip->base.status = MAD_STATUS_SA_TOO_MANY_RECS;
	}

    sa_cntxt->attribLen = attribOffset;
	sa_cntxt_data( sa_cntxt, sa_data, records * attribOffset );
	(void)sa_send_reply(maip, sa_cntxt );

	IB_EXIT("sa_HFTControlRecord", VSTATUS_OK);
	return(VSTATUS_OK);
}

Status_t
sa_HFTableSelectRecord(Mai_t *maip, sa_cntxt_t* sa_cntxt ) {
	uint32_t	records;
	uint16_t	attribOffset;

	IB_ENTER("sa_HFTableSelectRecord", maip, 0, 0, 0);

//
//	Assume failure.
//
	records = 0;

	// Check Method
	if (maip->base.method == SA_CM_GET) {
		INCREMENT_COUNTER(smCounterSaRxGetHftTabSelRecord);
	} else if (maip->base.method == SA_CM_GETTABLE) {
		INCREMENT_COUNTER(smCounterSaRxGetTblHftTabSelRecord);
	} else {
		maip->base.status = MAD_STATUS_BAD_METHOD;
		IB_LOG_WARN_FMT(__func__, "invalid Method: %s (%u)",
			cs_getMethodText(maip->base.method), maip->base.method);
		(void)sa_send_reply(maip, sa_cntxt);
		IB_EXIT(__func__, VSTATUS_OK);
		return VSTATUS_OK;
	}
	// Check Base and Class Version
	if (maip->base.bversion == STL_BASE_VERSION && maip->base.cversion == STL_SA_CLASS_VERSION) {
		(void)sa_HFTableSelectRecord_GetTable(maip, &records);
	} else {
		// Generate an error response and return.
		maip->base.status = MAD_STATUS_BAD_CLASS;
		IB_LOG_WARN_FMT(__func__, "invalid Base and/or Class Versions: Base %u, Class %u",
			maip->base.bversion, maip->base.cversion);
		(void)sa_send_reply(maip, sa_cntxt);
		IB_EXIT(__func__, VSTATUS_OK);
		return VSTATUS_OK;
	}

	attribOffset = Calculate_Padding(sizeof(STL_HIERARCHICAL_TABLE_SELECT_RECORD)) + sizeof(STL_HIERARCHICAL_TABLE_SELECT_RECORD);
//
//	Determine reply status
//

	if (maip->base.status != MAD_STATUS_OK) {
		records = 0;
	} else if (records == 0) {
		maip->base.status = MAD_STATUS_SA_NO_RECORDS;
	} else if ((maip->base.method == SA_CM_GET) && (records != 1)) {
        IB_LOG_WARN("sa_HFTableSelectRecord: too many records for SA_CM_GET:", records);
        records = 0;
		maip->base.status = MAD_STATUS_SA_TOO_MANY_RECS;
	}

    sa_cntxt->attribLen = attribOffset;
	sa_cntxt_data( sa_cntxt, sa_data, records * attribOffset );
	(void)sa_send_reply(maip, sa_cntxt );

	IB_EXIT("sa_HFTableSelectRecord", VSTATUS_OK);
	return(VSTATUS_OK);
}

Status_t
sa_HFTableControlRecord(Mai_t *maip, sa_cntxt_t* sa_cntxt ) {
	uint32_t	records;
	uint16_t	attribOffset;

	IB_ENTER("sa_HFTableRecord", maip, 0, 0, 0);

//
//	Assume failure.
//
	records = 0;

	// Check Method
	if (maip->base.method == SA_CM_GET) {
		INCREMENT_COUNTER(smCounterSaRxGetHftTabCtrlRecord);
	} else if (maip->base.method == SA_CM_GETTABLE) {
		INCREMENT_COUNTER(smCounterSaRxGetTblHftTabCtrlRecord);
	} else {
		maip->base.status = MAD_STATUS_BAD_METHOD;
		IB_LOG_WARN_FMT(__func__, "invalid Method: %s (%u)",
			cs_getMethodText(maip->base.method), maip->base.method);
		(void)sa_send_reply(maip, sa_cntxt);
		IB_EXIT(__func__, VSTATUS_OK);
		return VSTATUS_OK;
	}
	// Check Base and Class Version
	if (maip->base.bversion == STL_BASE_VERSION && maip->base.cversion == STL_SA_CLASS_VERSION) {
		(void)sa_HFTableControlRecord_GetTable(maip, &records);
	} else {
		// Generate an error response and return.
		maip->base.status = MAD_STATUS_BAD_CLASS;
		IB_LOG_WARN_FMT(__func__, "invalid Base and/or Class Versions: Base %u, Class %u",
			maip->base.bversion, maip->base.cversion);
		(void)sa_send_reply(maip, sa_cntxt);
		IB_EXIT(__func__, VSTATUS_OK);
		return VSTATUS_OK;
	}

	attribOffset = Calculate_Padding(sizeof(STL_HIERARCHICAL_TABLE_CONTROL_RECORD)) + sizeof(STL_HIERARCHICAL_TABLE_CONTROL_RECORD);

//
//	Determine reply status
//
	if (maip->base.status != MAD_STATUS_OK) {
		records = 0;
	} else if (records == 0) {
		maip->base.status = MAD_STATUS_SA_NO_RECORDS;
	} else if ((maip->base.method == SA_CM_GET) && (records != 1)) {
        IB_LOG_WARN("sa_HFTableControlRecord: too many records for SA_CM_GET:", records);
        records = 0;
		maip->base.status = MAD_STATUS_SA_TOO_MANY_RECS;
	}

    sa_cntxt->attribLen = attribOffset;
	sa_cntxt_data( sa_cntxt, sa_data, records * attribOffset );
	(void)sa_send_reply(maip, sa_cntxt );

	IB_EXIT("sa_HFTableRecord", VSTATUS_OK);
	return(VSTATUS_OK);
}

/*----------------------- FDB TCAM -----------------------------*/

Status_t
sa_HFTOverrideRecord(Mai_t *maip, sa_cntxt_t* sa_cntxt ) {
	uint32_t	records;
	uint16_t	attribOffset;

	IB_ENTER("sa_HFTOverrideRecord", maip, 0, 0, 0);

	//
	//	Assume failure.
	//
	records = 0;

	// Check Method
	if (maip->base.method == SA_CM_GET) {
		INCREMENT_COUNTER(smCounterSaRxGetHftOverrideRecord);
	} else if (maip->base.method == SA_CM_GETTABLE) {
		INCREMENT_COUNTER(smCounterSaRxGetTblHftOverrideRecord);
	} else {
		maip->base.status = MAD_STATUS_BAD_METHOD;
		IB_LOG_WARN_FMT(__func__, "invalid Method: %s (%u)",
			cs_getMethodText(maip->base.method), maip->base.method);
		(void)sa_send_reply(maip, sa_cntxt);
		IB_EXIT(__func__, VSTATUS_OK);
		return VSTATUS_OK;
	}
	// Check Base and Class Version
	if (maip->base.bversion == STL_BASE_VERSION && maip->base.cversion == STL_SA_CLASS_VERSION) {
		(void)sa_HFTOverrideRecord_GetTable(maip, &records);
	} else {
		// Generate an error response and return.
		maip->base.status = MAD_STATUS_BAD_CLASS;
		IB_LOG_WARN_FMT(__func__, "invalid Base and/or Class Versions: Base %u, Class %u",
			maip->base.bversion, maip->base.cversion);
		(void)sa_send_reply(maip, sa_cntxt);
		IB_EXIT(__func__, VSTATUS_OK);
		return VSTATUS_OK;
	}

	attribOffset = Calculate_Padding(sizeof(STL_HIERARCHICAL_OVERRIDE_RECORD)) + sizeof(STL_HIERARCHICAL_OVERRIDE_RECORD);

	//
	//	Determine reply status
	//
	if (maip->base.status != MAD_STATUS_OK) {
		records = 0;
	} else if (records == 0) {
		maip->base.status = MAD_STATUS_SA_NO_RECORDS;
	} else if ((maip->base.method == SA_CM_GET) && (records != 1)) {
        IB_LOG_WARN("sa_HFTOverrideRecord: too many records for SA_CM_GET:", records);
        records = 0;
		maip->base.status = MAD_STATUS_SA_TOO_MANY_RECS;
	}

    sa_cntxt->attribLen = attribOffset;
	sa_cntxt_data( sa_cntxt, sa_data, records * attribOffset );
	(void)sa_send_reply(maip, sa_cntxt );

	IB_EXIT("sa_HFTOverrideRecord", VSTATUS_OK);
	return(VSTATUS_OK);
}

/*----------------------- FDB BCAM -----------------------------*/

Status_t
sa_HFTBcamOverrideRecord(Mai_t *maip, sa_cntxt_t* sa_cntxt ) {
	uint32_t	records;
	uint16_t	attribOffset;

	IB_ENTER("sa_HFTBcamOverrideRecord", maip, 0, 0, 0);

	//
	//	Assume failure.
	//
	records = 0;

	// Check Method
	if (maip->base.method == SA_CM_GET) {
		INCREMENT_COUNTER(smCounterSaRxGetHftBcamOverrideRecord);
	} else if (maip->base.method == SA_CM_GETTABLE) {
		INCREMENT_COUNTER(smCounterSaRxGetTblHftBcamOverrideRecord);
	} else {
		maip->base.status = MAD_STATUS_BAD_METHOD;
		IB_LOG_WARN_FMT(__func__, "invalid Method: %s (%u)",
			cs_getMethodText(maip->base.method), maip->base.method);
		(void)sa_send_reply(maip, sa_cntxt);
		IB_EXIT(__func__, VSTATUS_OK);
		return VSTATUS_OK;
	}
	// Check Base and Class Version
	if (maip->base.bversion == STL_BASE_VERSION && maip->base.cversion == STL_SA_CLASS_VERSION) {
		(void)sa_HFTBcamOverrideRecord_GetTable(maip, &records);
	} else {
		// Generate an error response and return.
		maip->base.status = MAD_STATUS_BAD_CLASS;
		IB_LOG_WARN_FMT(__func__, "invalid Base and/or Class Versions: Base %u, Class %u",
			maip->base.bversion, maip->base.cversion);
		(void)sa_send_reply(maip, sa_cntxt);
		IB_EXIT(__func__, VSTATUS_OK);
		return VSTATUS_OK;
	}

	attribOffset = Calculate_Padding(sizeof(STL_HIERARCHICAL_BCAM_OVERRIDE_RECORD)) + sizeof(STL_HIERARCHICAL_BCAM_OVERRIDE_RECORD);

	//
	//	Determine reply status
	//
	if (maip->base.status != MAD_STATUS_OK) {
		records = 0;
	} else if (records == 0) {
		maip->base.status = MAD_STATUS_SA_NO_RECORDS;
	} else if ((maip->base.method == SA_CM_GET) && (records != 1)) {
        IB_LOG_WARN("sa_HFTBcamOverrideRecord: too many records for SA_CM_GET:", records);
        records = 0;
		maip->base.status = MAD_STATUS_SA_TOO_MANY_RECS;
	}

    sa_cntxt->attribLen = attribOffset;
	sa_cntxt_data( sa_cntxt, sa_data, records * attribOffset );
	(void)sa_send_reply(maip, sa_cntxt );

	IB_EXIT("sa_HFTBcamOverrideRecord", VSTATUS_OK);
	return(VSTATUS_OK);
}

/*------------------------- FDB ------------------------------*/
Status_t
sa_HFTableRecord_Set(uint8_t *hftp, Node_t *nodep, STL_HFT_DATA* hft, int block) {
	STL_LID		    lid;
	Port_t          *hftPortp;
	STL_HIERARCHICAL_FORWARDING_TABLE_RECORD *hftRecord = (STL_HIERARCHICAL_FORWARDING_TABLE_RECORD*) hftp;

	IB_ENTER("sa_HFTableRecord_Set", hftp, nodep, hft, block);

	if (!sm_valid_port((hftPortp = sm_get_port(nodep,0)))) {
		IB_LOG_ERROR0("sa_HFTableRecord_Set: failed to get port");
		IB_EXIT("sa_HFTableRecord_Set", VSTATUS_BAD);
		return(VSTATUS_BAD);
	}

	lid = hftPortp->portData->lid;

	hftRecord->RID.LID = lid;
	hftRecord->RID.Table = hft->TableNum;
	hftRecord->RID.Blocks = MIN(STL_HFT_BLOCKS(hft->TableSize, OPORTS_PER_BLOCK) - block, STL_SA_HFT_BLKS_PER_RECORD);
	hftRecord->RID.BlockNum = block;
	hftRecord->RID.Reserved1 = 0;
	hftRecord->RID.Reserved2 = 0;

	memcpy((void *)hftRecord->PortSelectMask, (void *)&hft->Ports, STL_PORT_SELECTMASK_SIZE);
	memcpy((void *)hftRecord->Hft, (void *)&hft->Hft.Routes[block], sizeof(STL_HFT_BLK)*hftRecord->RID.Blocks);

	BSWAP_STL_HIERARCHICAL_FORWARDING_TABLE_RECORD(hftRecord);

	IB_EXIT("sa_HFTableRecord_Set", VSTATUS_OK);
	return(VSTATUS_OK);
}

Status_t
sa_HFTableRecord_GetTable(Mai_t *maip, uint32_t *records) {
	uint8_t		*data;
	uint32_t	bytes;
	uint16_t	totalBlocks, b;
	Node_t		*nodep;
	STL_SA_MAD	samad;
	Status_t	status;
	bool_t		checkLid;
	STL_HFT_DATA	*hft;
	STL_LID		portZeroLid = 0;

	IB_ENTER("sa_HFTableRecord_GetTable", maip, *records, 0, 0);

	*records = 0;
	data = sa_data;
	bytes = Calculate_Padding(sizeof(STL_HIERARCHICAL_FORWARDING_TABLE_RECORD));

//
//  Verify the size of the data received for the request
//
	if ( maip->datasize-sizeof(STL_SA_MAD_HEADER) < sizeof(STL_HIERARCHICAL_FORWARDING_TABLE_RECORD) ) {
		IB_LOG_ERROR_FMT(__func__,
			"invalid MAD length; size of STL_HIERARCHICAL_FORWARDING_TABLE_RECORD[%"PRISZT"], datasize[%d]",
			sizeof(STL_HIERARCHICAL_FORWARDING_TABLE_RECORD), (int)(maip->datasize-sizeof(STL_SA_MAD_HEADER)));
		maip->base.status = MAD_STATUS_SA_REQ_INVALID;
		IB_EXIT("sa_HFTableRecord_GetTable", MAD_STATUS_SA_REQ_INVALID);
		return (MAD_STATUS_SA_REQ_INVALID);
	}

	BSWAPCOPY_STL_SA_MAD((STL_SA_MAD*)maip->data, &samad, sizeof(STL_HIERARCHICAL_FORWARDING_TABLE_RECORD));

	checkLid = (samad.header.mask & STL_HFT_RECORD_COMP_LID);
	if (checkLid) {
		portZeroLid = ntoh32(((STL_HIERARCHICAL_FORWARDING_TABLE_RECORD*)samad.data)->RID.LID);
		samad.header.mask ^= STL_HFT_RECORD_COMP_LID;
	}

//
//	Create the template mask for the lookup.
//
	status = sa_create_template_mask(maip->base.aid, samad.header.mask);
	if (status != VSTATUS_OK) {
		IB_EXIT("sa_HFTableRecord_GetTable", status);
		return(status);
	}

//
//      Load the HFTableRecords in the sa_data response
//
	(void)vs_rdlock(&old_topology_lock);

	if (checkLid) {
		if (sm_find_node_and_port_lid(&old_topology, portZeroLid, &nodep) != NULL) {
			if (nodep->nodeInfo.NodeType != NI_TYPE_SWITCH) goto done;
			if (nodep->switchInfo.RoutingMode.Enabled != STL_ROUTE_HIERARCHICAL) goto done;
			for (hft = nodep->hft[STL_HFT_ROUTE_DATA]; hft; hft=hft->next) {
				totalBlocks = STL_HFT_BLOCKS(hft->TableSize, OPORTS_PER_BLOCK);
				for (b=0; b<totalBlocks; b+=STL_SA_HFT_BLKS_PER_RECORD) {
					if ((status = sa_check_len(data, sizeof(STL_HIERARCHICAL_FORWARDING_TABLE_RECORD), bytes)) != VSTATUS_OK) {
						maip->base.status = MAD_STATUS_SA_NO_RESOURCES;
						IB_LOG_ERROR_FMT( "sa_HFTableRecord_GetTable",
				   			"Reached size limit at %d records", *records);
						goto done;
					}
					if ((status = sa_HFTableRecord_Set(data, nodep, hft, b)) != VSTATUS_OK) {
						maip->base.status = MAD_STATUS_SA_NO_RESOURCES;
						goto done;
					}
					(void)sa_template_test_mask(samad.header.mask, samad.data, &data, 
							sizeof(STL_HIERARCHICAL_FORWARDING_TABLE_RECORD), bytes, records);
				}
			}
		}
	} else {
		for_all_switch_nodes(&old_topology, nodep) {
			if (nodep->switchInfo.RoutingMode.Enabled != STL_ROUTE_HIERARCHICAL) {
				continue;
			}
			for (hft = nodep->hft[STL_HFT_ROUTE_DATA]; hft; hft=hft->next) {
				totalBlocks = STL_HFT_BLOCKS(hft->TableSize, OPORTS_PER_BLOCK);
				for (b=0; b<totalBlocks; b+=STL_SA_HFT_BLKS_PER_RECORD) {
					if ((status = sa_check_len(data, sizeof(STL_HIERARCHICAL_FORWARDING_TABLE_RECORD), bytes)) != VSTATUS_OK) {
						maip->base.status = MAD_STATUS_SA_NO_RESOURCES;
						IB_LOG_ERROR_FMT( "sa_HFTableRecord_GetTable",
					   		"Reached size limit at %d records", *records);
						goto done;
					}
					if ((status = sa_HFTableRecord_Set(data, nodep, hft, b)) != VSTATUS_OK) {
						maip->base.status = MAD_STATUS_SA_NO_RESOURCES;
						goto done;
					}
					(void)sa_template_test_mask(samad.header.mask, samad.data, &data, 
							sizeof(STL_HIERARCHICAL_FORWARDING_TABLE_RECORD), bytes, records);
				}
			}
		}
	}

done:
	(void)vs_rwunlock(&old_topology_lock);

	IB_EXIT("sa_HFTableRecord_GetTable", status);
	return(status);
}

/*------------------------- Control ------------------------------*/
Status_t
sa_HFTControlRecord_Set(uint8_t *hftp, Node_t *nodep, STL_HFT_DATA* hft) {
	STL_LID		    lid;
	Port_t          *hftPortp;
	STL_HIERARCHICAL_CONTROL_RECORD *hftRecord = (STL_HIERARCHICAL_CONTROL_RECORD*) hftp;

	IB_ENTER("sa_HFTControlRecord_Set", hftp, nodep, hft, 0);

	if (!sm_valid_port((hftPortp = sm_get_port(nodep, 0)))) {
		IB_LOG_ERROR0("sa_HFTControlRecord_Set: failed to get port");
		IB_EXIT("sa_HFTControlRecord_Set", VSTATUS_BAD);
		return(VSTATUS_BAD);
	}

	lid = hftPortp->portData->lid;

	hftRecord->RID.LID = lid;

	memcpy((void *)&hftRecord->HftControl, (void *)hft->Hft.Control, sizeof(STL_HIERARCHICAL_CONTROL));

	BSWAP_STL_HIERARCHICAL_CONTROL_RECORD(hftRecord);

	IB_EXIT("sa_HFTControlRecord_Set", VSTATUS_OK);
	return(VSTATUS_OK);
}

Status_t
sa_HFTControlRecord_GetTable(Mai_t *maip, uint32_t *records) {
	uint8_t		*data;
	uint32_t	bytes;
	Node_t		*nodep;
	STL_SA_MAD	samad;
	Status_t	status;
	bool_t		checkLid;
	STL_LID		portZeroLid = 0;

	IB_ENTER("sa_HFTControlRecord_GetTable", maip, *records, 0, 0);

	*records = 0;
	data = sa_data;
	bytes = Calculate_Padding(sizeof(STL_HIERARCHICAL_CONTROL_RECORD));

//
//  Verify the size of the data received for the request
//
	if ( maip->datasize-sizeof(STL_SA_MAD_HEADER) < sizeof(STL_HIERARCHICAL_CONTROL_RECORD) ) {
		IB_LOG_ERROR_FMT(__func__,
			"invalid MAD length; size of STL_HIERARCHICAL_CONTROL_RECORD[%"PRISZT"], datasize[%d]",
			sizeof(STL_HIERARCHICAL_CONTROL_RECORD), (int)(maip->datasize-sizeof(STL_SA_MAD_HEADER)));
		maip->base.status = MAD_STATUS_SA_REQ_INVALID;
		IB_EXIT("sa_HFTControlRecord_GetTable", MAD_STATUS_SA_REQ_INVALID);
		return (MAD_STATUS_SA_REQ_INVALID);
	}

	BSWAPCOPY_STL_SA_MAD((STL_SA_MAD*)maip->data, &samad, sizeof(STL_HIERARCHICAL_CONTROL_RECORD));

	checkLid = (samad.header.mask & STL_HFT_CONTROL_RECORD_COMP_LID);
	if (checkLid) {
		portZeroLid = ntoh32(((STL_HIERARCHICAL_CONTROL_RECORD*)samad.data)->RID.LID);
		samad.header.mask ^= STL_HFT_CONTROL_RECORD_COMP_LID;
	}

//
//	Create the template mask for the lookup.
//
	status = sa_create_template_mask(maip->base.aid, samad.header.mask);
	if (status != VSTATUS_OK) {
		IB_EXIT("sa_HFTControlRecord_GetTable", status);
		return(status);
	}

//
//      Load the HFTControlRecords in the sa_data response
//
	(void)vs_rdlock(&old_topology_lock);

	if (checkLid) {
		if (sm_find_node_and_port_lid(&old_topology, portZeroLid, &nodep) != NULL) {
			if (nodep->nodeInfo.NodeType != NI_TYPE_SWITCH) goto done;
			if ((nodep->switchInfo.RoutingMode.Enabled != STL_ROUTE_HIERARCHICAL) && (!sm_IsLftFgarEnable(nodep))) goto done;
			if (!nodep->hft[STL_HFT_CONTROL_DATA]) goto done;
			if ((status = sa_check_len(data, sizeof(STL_HIERARCHICAL_CONTROL_RECORD), bytes)) != VSTATUS_OK) {
				maip->base.status = MAD_STATUS_SA_NO_RESOURCES;
				IB_LOG_ERROR_FMT( "sa_HFTControlRecord_GetTable",
			  			"Reached size limit at %d records", *records);

			} else if ((status = sa_HFTControlRecord_Set(data, nodep, nodep->hft[STL_HFT_CONTROL_DATA])) != VSTATUS_OK) {
				maip->base.status = MAD_STATUS_SA_NO_RESOURCES;

			} else {
				(void)sa_template_test_mask(samad.header.mask, samad.data, &data, 
						sizeof(STL_HIERARCHICAL_CONTROL_RECORD), bytes, records);
			}
		}
	} else {
		for_all_switch_nodes(&old_topology, nodep) {
			if ((nodep->switchInfo.RoutingMode.Enabled != STL_ROUTE_HIERARCHICAL) && (!sm_IsLftFgarEnable(nodep))) {
				continue;
			}
			if (!nodep->hft[STL_HFT_CONTROL_DATA]) continue;
			if ((status = sa_check_len(data, sizeof(STL_HIERARCHICAL_CONTROL_RECORD), bytes)) != VSTATUS_OK) {
				maip->base.status = MAD_STATUS_SA_NO_RESOURCES;
				IB_LOG_ERROR_FMT( "sa_HFTControlRecord_GetTable",
			   		"Reached size limit at %d records", *records);
				break;
			}
			if ((status = sa_HFTControlRecord_Set(data, nodep, nodep->hft[STL_HFT_CONTROL_DATA])) != VSTATUS_OK) {
				maip->base.status = MAD_STATUS_SA_NO_RESOURCES;

			} else {
				(void)sa_template_test_mask(samad.header.mask, samad.data, &data, 
						sizeof(STL_HIERARCHICAL_CONTROL_RECORD), bytes, records);
			}
		}
	}

done:
	(void)vs_rwunlock(&old_topology_lock);

	IB_EXIT("sa_HFTControlRecord_GetTable", status);
	return(status);
}

/*------------------------- Table Select ------------------------------*/
Status_t
sa_HFTableSelectRecord_Set(uint8_t *hftp, Node_t *nodep, STL_HFT_DATA* hft, int block) {
	STL_LID		    lid;
	Port_t          *hftPortp;
	STL_HIERARCHICAL_TABLE_SELECT_RECORD *hftRecord = (STL_HIERARCHICAL_TABLE_SELECT_RECORD*) hftp;

	IB_ENTER("sa_HFTableSelectRecord_Set", hftp, nodep, hft, block);

	if (!sm_valid_port((hftPortp = sm_get_port(nodep,0)))) {
		IB_LOG_ERROR0("sa_HFTableSelectRecord_Set: failed to get port");
		IB_EXIT("sa_HFTableSelectRecord_Set", VSTATUS_BAD);
		return(VSTATUS_BAD);
	}

	lid = hftPortp->portData->lid;

	hftRecord->RID.LID = lid;
	hftRecord->RID.EntryNum = block * STL_SA_HFT_SELECTS_PER_RECORD;

	hftRecord->Entries = MIN(hft->TableSize-hftRecord->RID.EntryNum, STL_SA_HFT_SELECTS_PER_RECORD);

	memcpy((void *)&hftRecord->HftSelect, (void *)&hft->Hft.Select[block * STL_SA_HFT_SELECTS_PER_RECORD], sizeof(STL_HFT_SELECT)*hftRecord->Entries);

	BSWAP_STL_HIERARCHICAL_TABLE_SELECT_RECORD(hftRecord);

	IB_EXIT("sa_HFTableSelectRecord_Set", VSTATUS_OK);
	return(VSTATUS_OK);
}

Status_t
sa_HFTableSelectRecord_GetTable(Mai_t *maip, uint32_t *records) {
	uint8_t		*data;
	uint32_t	bytes;
	uint16_t	totalBlocks, b;
	Node_t		*nodep;
	STL_SA_MAD	samad;
	Status_t	status;
	bool_t		checkLid;
	STL_LID		portZeroLid = 0;
	STL_HFT_DATA	*hft;

	IB_ENTER("sa_HFTableSelectRecord_GetTable", maip, *records, 0, 0);

	*records = 0;
	data = sa_data;
	bytes = Calculate_Padding(sizeof(STL_HIERARCHICAL_TABLE_SELECT_RECORD));

//
//  Verify the size of the data received for the request
//
	if ( maip->datasize-sizeof(STL_SA_MAD_HEADER) < sizeof(STL_HIERARCHICAL_TABLE_SELECT_RECORD) ) {
		IB_LOG_ERROR_FMT(__func__,
			"invalid MAD length; size of STL_HIERARCHICAL_TABLE_SELECT_RECORD[%"PRISZT"], datasize[%d]",
			sizeof(STL_HIERARCHICAL_TABLE_SELECT_RECORD), (int)(maip->datasize-sizeof(STL_SA_MAD_HEADER)));
		maip->base.status = MAD_STATUS_SA_REQ_INVALID;
		IB_EXIT("sa_HFTableSelectRecord_GetTable", MAD_STATUS_SA_REQ_INVALID);
		return (MAD_STATUS_SA_REQ_INVALID);
	}

	BSWAPCOPY_STL_SA_MAD((STL_SA_MAD*)maip->data, &samad, sizeof(STL_HIERARCHICAL_TABLE_SELECT_RECORD));

	checkLid = (samad.header.mask & STL_HFT_TABLE_SELECT_RECORD_COMP_LID);
	if (checkLid) {
		portZeroLid = ntoh32(((STL_HIERARCHICAL_TABLE_SELECT_RECORD*)samad.data)->RID.LID);
		samad.header.mask ^= STL_HFT_TABLE_SELECT_RECORD_COMP_LID;
	}

//
//	Create the template mask for the lookup.
//
	status = sa_create_template_mask(maip->base.aid, samad.header.mask);
	if (status != VSTATUS_OK) {
		IB_EXIT("sa_HFTableSelectRecord_GetTable", status);
		return(status);
	}

//
//      Load the HFTableSelectRecords in the sa_data response
//
	(void)vs_rdlock(&old_topology_lock);

	if (checkLid) {
		if (sm_find_node_and_port_lid(&old_topology, portZeroLid, &nodep) != NULL) {
			if (nodep->nodeInfo.NodeType != NI_TYPE_SWITCH) goto done;
			if ((nodep->switchInfo.RoutingMode.Enabled != STL_ROUTE_HIERARCHICAL) && (!sm_IsLftFgarEnable(nodep))) goto done;
			if (!nodep->hft[STL_HFT_SELECT_DATA]) goto done;
			hft = nodep->hft[STL_HFT_SELECT_DATA];
			totalBlocks = STL_HFT_BLOCKS(hft->TableSize, STL_SA_HFT_SELECTS_PER_RECORD);
			for (b=0; b<totalBlocks; b++) {
				if ((status = sa_check_len(data, sizeof(STL_HIERARCHICAL_TABLE_SELECT_RECORD), bytes)) != VSTATUS_OK) {
					maip->base.status = MAD_STATUS_SA_NO_RESOURCES;
					IB_LOG_ERROR_FMT( "sa_HFTableSelectRecord_GetTable",
			   			"Reached size limit at %d records", *records);
					break;
				}
				if ((status = sa_HFTableSelectRecord_Set(data, nodep, hft, b)) != VSTATUS_OK) {
					maip->base.status = MAD_STATUS_SA_NO_RESOURCES;
					break;
				}
				(void)sa_template_test_mask(samad.header.mask, samad.data, &data, 
						sizeof(STL_HIERARCHICAL_TABLE_SELECT_RECORD), bytes, records);
			}
		}
	} else {
		for_all_switch_nodes(&old_topology, nodep) {
			if ((nodep->switchInfo.RoutingMode.Enabled != STL_ROUTE_HIERARCHICAL) && (!sm_IsLftFgarEnable(nodep))) {
				continue;
			}
			if (!nodep->hft[STL_HFT_SELECT_DATA]) continue;
			hft = nodep->hft[STL_HFT_SELECT_DATA];
			totalBlocks = STL_HFT_BLOCKS(hft->TableSize, STL_SA_HFT_SELECTS_PER_RECORD);
			for (b=0; b<totalBlocks; b++) {
				if ((status = sa_check_len(data, sizeof(STL_HIERARCHICAL_TABLE_SELECT_RECORD), bytes)) != VSTATUS_OK) {
					maip->base.status = MAD_STATUS_SA_NO_RESOURCES;
					IB_LOG_ERROR_FMT( "sa_HFTableSelectRecord_GetTable",
				   		"Reached size limit at %d records", *records);
					break;
				}
				if ((status = sa_HFTableSelectRecord_Set(data, nodep, hft, b)) != VSTATUS_OK) {
					maip->base.status = MAD_STATUS_SA_NO_RESOURCES;
					break;
				}
				(void)sa_template_test_mask(samad.header.mask, samad.data, &data, 
						sizeof(STL_HIERARCHICAL_TABLE_SELECT_RECORD), bytes, records);
			}
		}
	}

done:
	(void)vs_rwunlock(&old_topology_lock);

	IB_EXIT("sa_HFTableSelectRecord_GetTable", status);
	return(status);
}

/*------------------------- Table Control -----------------------------*/
Status_t
sa_HFTableControlRecord_Set(uint8_t *hftp, Node_t *nodep, STL_HFT_DATA* hft) {
	STL_LID		    lid;
	Port_t          *hftPortp;
	STL_HIERARCHICAL_TABLE_CONTROL_RECORD *hftRecord = (STL_HIERARCHICAL_TABLE_CONTROL_RECORD*) hftp;

	IB_ENTER("sa_HFTableControlRecord_Set", hftp, nodep, hft, 0);

	if (!sm_valid_port((hftPortp = sm_get_port(nodep,0)))) {
		IB_LOG_ERROR0("sa_HFTableControlRecord_Set: failed to get port");
		IB_EXIT("sa_HFTableControlRecord_Set", VSTATUS_BAD);
		return(VSTATUS_BAD);
	}

	lid = hftPortp->portData->lid;

	hftRecord->RID.LID = lid;
	hftRecord->RID.Table = hft->TableNum;
	hftRecord->RID.Reserved1 = 0;

	memcpy((void *)hftRecord->HftTableControl.PortSelectMask, (void *)&hft->Ports, STL_PORT_SELECTMASK_SIZE);
	memcpy((void *)&hftRecord->HftTableControl.HftTableControl, (void *)hft->Hft.TableControl, sizeof(STL_HFT_TBL_CONTROL));

	BSWAP_STL_HIERARCHICAL_TABLE_CONTROL_RECORD(hftRecord);

	IB_EXIT("sa_HFTableControlRecord_Set", VSTATUS_OK);
	return(VSTATUS_OK);
}

Status_t
sa_HFTableControlRecord_GetTable(Mai_t *maip, uint32_t *records) {
	uint8_t		*data;
	uint32_t	bytes;
	Node_t		*nodep;
	STL_SA_MAD	samad;
	Status_t	status;
	bool_t		checkLid;
	STL_LID		portZeroLid = 0;
	STL_HFT_DATA	*hft;

	IB_ENTER("sa_HFTableControlRecord_GetTable", maip, *records, 0, 0);

	*records = 0;
	data = sa_data;
	bytes = Calculate_Padding(sizeof(STL_HIERARCHICAL_TABLE_CONTROL_RECORD));

//
//  Verify the size of the data received for the request
//
	if ( maip->datasize-sizeof(STL_SA_MAD_HEADER) < sizeof(STL_HIERARCHICAL_TABLE_CONTROL_RECORD) ) {
		IB_LOG_ERROR_FMT(__func__,
			"invalid MAD length; size of STL_HIERARCHICAL_TABLE_CONTROL_RECORD[%"PRISZT"], datasize[%d]",
			sizeof(STL_HIERARCHICAL_TABLE_CONTROL_RECORD), (int)(maip->datasize-sizeof(STL_SA_MAD_HEADER)));
		maip->base.status = MAD_STATUS_SA_REQ_INVALID;
		IB_EXIT("sa_HFTableControlRecord_GetTable", MAD_STATUS_SA_REQ_INVALID);
		return (MAD_STATUS_SA_REQ_INVALID);
	}

	BSWAPCOPY_STL_SA_MAD((STL_SA_MAD*)maip->data, &samad, sizeof(STL_HIERARCHICAL_TABLE_CONTROL_RECORD));

	checkLid = (samad.header.mask & STL_HFT_TABLE_CONTROL_RECORD_COMP_LID);
	if (checkLid) {
		portZeroLid = ntoh32(((STL_HIERARCHICAL_TABLE_CONTROL_RECORD*)samad.data)->RID.LID);
		samad.header.mask ^= STL_HFT_TABLE_CONTROL_RECORD_COMP_LID;
	}

//
//	Create the template mask for the lookup.
//
	status = sa_create_template_mask(maip->base.aid, samad.header.mask);
	if (status != VSTATUS_OK) {
		IB_EXIT("sa_HFTableControlRecord_GetTable", status);
		return(status);
	}

//
//  Load the HFTableControlRecords in the sa_data response
//
	(void)vs_rdlock(&old_topology_lock);

	if (checkLid) {
		if (sm_find_node_and_port_lid(&old_topology, portZeroLid, &nodep) != NULL) {
			if (nodep->nodeInfo.NodeType != NI_TYPE_SWITCH) goto done;
			if ((nodep->switchInfo.RoutingMode.Enabled != STL_ROUTE_HIERARCHICAL) && (!sm_IsLftFgarEnable(nodep))) goto done;
			// hft[STL_HFT_TABLE_CONTROL_DATA] is a linked list; the for loop handles NULL (no records emitted)
			for (hft = nodep->hft[STL_HFT_TABLE_CONTROL_DATA]; hft; hft=hft->next) {
				if ((status = sa_check_len(data, sizeof(STL_HIERARCHICAL_TABLE_CONTROL_RECORD), bytes)) != VSTATUS_OK) {
					maip->base.status = MAD_STATUS_SA_NO_RESOURCES;
					IB_LOG_ERROR_FMT( "sa_HFTableControlRecord_GetTable",
				   		"Reached size limit at %d records", *records);
					break;
				}
				if ((status = sa_HFTableControlRecord_Set(data, nodep, hft)) != VSTATUS_OK) {
					maip->base.status = MAD_STATUS_SA_NO_RESOURCES;
					break;
				}
				(void)sa_template_test_mask(samad.header.mask, samad.data, &data, 
						sizeof(STL_HIERARCHICAL_TABLE_CONTROL_RECORD), bytes, records);
			}
		}
	} else {
		for_all_switch_nodes(&old_topology, nodep) {
			if ((nodep->switchInfo.RoutingMode.Enabled != STL_ROUTE_HIERARCHICAL) && (!sm_IsLftFgarEnable(nodep))) {
				continue;
			}
			// hft[STL_HFT_TABLE_CONTROL_DATA] is a linked list; the for loop handles NULL (no records emitted)
			for (hft = nodep->hft[STL_HFT_TABLE_CONTROL_DATA]; hft; hft=hft->next) {
				if ((status = sa_check_len(data, sizeof(STL_HIERARCHICAL_TABLE_CONTROL_RECORD), bytes)) != VSTATUS_OK) {
					maip->base.status = MAD_STATUS_SA_NO_RESOURCES;
					IB_LOG_ERROR_FMT( "sa_HFTableControlRecord_GetTable",
				   		"Reached size limit at %d records", *records);
					break;
				}
				if ((status = sa_HFTableControlRecord_Set(data, nodep, hft)) != VSTATUS_OK) {
					maip->base.status = MAD_STATUS_SA_NO_RESOURCES;
					break;
				}
				(void)sa_template_test_mask(samad.header.mask, samad.data, &data, 
						sizeof(STL_HIERARCHICAL_TABLE_CONTROL_RECORD), bytes, records);
			}
		}
	}

done:
	(void)vs_rwunlock(&old_topology_lock);

	IB_EXIT("sa_HFTableControlRecord_GetTable", status);
	return(status);
}

/*------------------------- FDB Override -----------------------------*/
Status_t
sa_HFTOverrideRecord_Set(uint8_t *hftp, Node_t *nodep, STL_HFT_DATA* hft, uint16 entry, int *lastEntrySet) {
	STL_LID		    lid;
	int				i;
	Port_t          *hftPortp;
	STL_HIERARCHICAL_OVERRIDE_RECORD *hftRecord = (STL_HIERARCHICAL_OVERRIDE_RECORD*) hftp;

	IB_ENTER("sa_HFTOverrideRecord_Set", hftp, nodep, hft, 0);

	if (!sm_valid_port((hftPortp = sm_get_port(nodep,0)))) {
		IB_LOG_ERROR0("sa_HFTOverrideRecord_Set: failed to get port");
		IB_EXIT("sa_HFTOverrideRecord_Set", VSTATUS_BAD);
		return(VSTATUS_BAD);
	}

	lid = hftPortp->portData->lid;
	
	memset(hftRecord, 0, sizeof(STL_HIERARCHICAL_OVERRIDE_RECORD));

	hftRecord->RID.LID = lid;

	if (nodep->switchInfo.HierarchicalOverrideCap)
		hftRecord->RID.EntrySize = nodep->switchInfo.HierarchicalFDBCap/nodep->switchInfo.HierarchicalOverrideCap;

	memcpy((void *)hftRecord->PortSelectMask, (void *)&hft->Ports, STL_PORT_SELECTMASK_SIZE);
	*lastEntrySet = -1;

	for (i=entry; i<hft->TableSize; i++) {
		if (hftRecord->RID.Entries >= STL_SA_HFT_OVERRIDES_PER_RECORD) break;
		if (!hft->Hft.Overrides[i].s.Valid) continue;
		memcpy((void *)&hftRecord->Overrides[hftRecord->RID.Entries], (void *)&hft->Hft.Overrides[i], sizeof(STL_HFT_OVERRIDE));
		*lastEntrySet = i;
		hftRecord->RID.Entries++;
	}

	BSWAP_STL_HIERARCHICAL_OVERRIDE_RECORD(hftRecord, 1);

	IB_EXIT("sa_HFTOverrideRecord_Set", VSTATUS_OK);
	return(VSTATUS_OK);
}

Status_t
sa_HFTOverrideRecord_GetTable(Mai_t *maip, uint32_t *records) {
	uint8_t		*data;
	uint32_t	bytes;
	int 		e;
	Node_t		*nodep;
	STL_SA_MAD	samad;
	Status_t	status;
	bool_t		checkLid;
	STL_LID		portZeroLid = 0;
	STL_HFT_DATA	*hft;
	int			lastEntrySet = -1;

	IB_ENTER("sa_HFTOverrideRecord_GetTable", maip, *records, 0, 0);

	*records = 0;
	data = sa_data;
	bytes = Calculate_Padding(sizeof(STL_HIERARCHICAL_OVERRIDE_RECORD));

//
//  Verify the size of the data received for the request
//
	if ( maip->datasize-sizeof(STL_SA_MAD_HEADER) < sizeof(STL_HIERARCHICAL_OVERRIDE_RECORD) ) {
		IB_LOG_ERROR_FMT(__func__,
			"invalid MAD length; size of STL_HIERARCHICAL_OVERRIDE_RECORD[%"PRISZT"], datasize[%d]",
			sizeof(STL_HIERARCHICAL_OVERRIDE_RECORD), (int)(maip->datasize-sizeof(STL_SA_MAD_HEADER)));
		maip->base.status = MAD_STATUS_SA_REQ_INVALID;
		IB_EXIT("sa_HFTOverrideRecord_GetTable", MAD_STATUS_SA_REQ_INVALID);
		return (MAD_STATUS_SA_REQ_INVALID);
	}

	BSWAPCOPY_STL_SA_MAD((STL_SA_MAD*)maip->data, &samad, sizeof(STL_HIERARCHICAL_OVERRIDE_RECORD));

	checkLid = (samad.header.mask & STL_HFT_OVERRIDE_RECORD_COMP_LID);
	if (checkLid) {
		portZeroLid = ntoh32(((STL_HIERARCHICAL_OVERRIDE_RECORD*)samad.data)->RID.LID);
		samad.header.mask ^= STL_HFT_OVERRIDE_RECORD_COMP_LID;
	}

//
//	Create the template mask for the lookup.
//
	status = sa_create_template_mask(maip->base.aid, samad.header.mask);
	if (status != VSTATUS_OK) {
		IB_EXIT("sa_HFTOverrideRecord_GetTable", status);
		return(status);
	}

//
//  Load the HFTOverrideRecords in the sa_data response
//
	(void)vs_rdlock(&old_topology_lock);

	if (checkLid) {
		if (sm_find_node_and_port_lid(&old_topology, portZeroLid, &nodep) != NULL) {
			if (nodep->nodeInfo.NodeType != NI_TYPE_SWITCH) goto done;
			if (nodep->switchInfo.RoutingMode.Enabled != STL_ROUTE_HIERARCHICAL) goto done;
			for (hft = nodep->hft[STL_HFT_OVERRIDE_DATA]; hft; hft=hft->next) {
				for (e=0; e<hft->TableSize; e=lastEntrySet+1) {
					if ((status = sa_check_len(data, sizeof(STL_HIERARCHICAL_OVERRIDE_RECORD), bytes)) != VSTATUS_OK) {
						maip->base.status = MAD_STATUS_SA_NO_RESOURCES;
						IB_LOG_ERROR_FMT( "sa_HFTOverrideRecord_GetTable",
				   			"Reached size limit at %d records", *records);
						goto done;
					}
					if ((status = sa_HFTOverrideRecord_Set(data, nodep, hft, e, &lastEntrySet)) != VSTATUS_OK) {
						maip->base.status = MAD_STATUS_SA_NO_RESOURCES;
						goto done;
					}
					if (lastEntrySet > -1 || e==0)
						(void)sa_template_test_mask(samad.header.mask, samad.data, &data, 
							sizeof(STL_HIERARCHICAL_OVERRIDE_RECORD), bytes, records);
					if (lastEntrySet == -1) break;
				}
			}
		}
	} else {
		for_all_switch_nodes(&old_topology, nodep) {
			if (nodep->switchInfo.RoutingMode.Enabled != STL_ROUTE_HIERARCHICAL) {
				continue;
			}
			for (hft = nodep->hft[STL_HFT_OVERRIDE_DATA]; hft; hft=hft->next) {
				for (e=0; e<hft->TableSize; e=lastEntrySet+1) {
					if ((status = sa_check_len(data, sizeof(STL_HIERARCHICAL_OVERRIDE_RECORD), bytes)) != VSTATUS_OK) {
						maip->base.status = MAD_STATUS_SA_NO_RESOURCES;
						IB_LOG_ERROR_FMT( "sa_HFTOverrideRecord_GetTable",
				   			"Reached size limit at %d records", *records);
						goto done;
					}
					if ((status = sa_HFTOverrideRecord_Set(data, nodep, hft, e, &lastEntrySet)) != VSTATUS_OK) {
						maip->base.status = MAD_STATUS_SA_NO_RESOURCES;
						goto done;
					}
					if (lastEntrySet > -1 || e==0)
						(void)sa_template_test_mask(samad.header.mask, samad.data, &data, 
							sizeof(STL_HIERARCHICAL_OVERRIDE_RECORD), bytes, records);
					if (lastEntrySet == -1) break;
				}
			}
		}
	}

done:
	(void)vs_rwunlock(&old_topology_lock);

	IB_EXIT("sa_HFTOverrideRecord_GetTable", status);
	return(status);
}

/*------------------------- FDB BCAM Override -----------------------------*/
Status_t
sa_HFTBcamOverrideRecord_Set(uint8_t *hftp, Node_t *nodep, STL_HFT_DATA* hft, uint16 entry, int *lastEntrySet) {
	STL_LID		    lid;
	int				i;
	Port_t          *hftPortp;
	STL_HIERARCHICAL_BCAM_OVERRIDE_RECORD *hftRecord = (STL_HIERARCHICAL_BCAM_OVERRIDE_RECORD*) hftp;

	IB_ENTER("sa_HFTBcamOverrideRecord_Set", hftp, nodep, hft, 0);

	if (!sm_valid_port((hftPortp = sm_get_port(nodep,0)))) {
		IB_LOG_ERROR0("sa_HFTBcamOverrideRecord_Set: failed to get port");
		IB_EXIT("sa_HFTBcamOverrideRecord_Set", VSTATUS_BAD);
		return(VSTATUS_BAD);
	}

	lid = hftPortp->portData->lid;
	
	memset(hftRecord, 0, sizeof(STL_HIERARCHICAL_BCAM_OVERRIDE_RECORD));

	hftRecord->RID.LID = lid;

	if (nodep->switchInfo.HierarchicalOverrideCap)
		hftRecord->RID.EntrySize = nodep->switchInfo.HierarchicalFDBCap/nodep->switchInfo.HierarchicalOverrideCap;

	memcpy((void *)hftRecord->PortSelectMask, (void *)&hft->Ports, STL_PORT_SELECTMASK_SIZE);
	*lastEntrySet = -1;

	for (i=entry; i<hft->TableSize; i++) {
		if (hftRecord->RID.Entries >= STL_SA_HFT_OVERRIDES_PER_RECORD) break;
		if (!hft->Hft.BcamOverrides[i].s.Valid) continue;
		memcpy((void *)&hftRecord->Overrides[hftRecord->RID.Entries],
			(void *)&hft->Hft.BcamOverrides[i], sizeof(STL_HFT_BCAM_OVERRIDE));
		*lastEntrySet = i;
		hftRecord->RID.Entries++;
	}

	BSWAP_STL_HIERARCHICAL_BCAM_OVERRIDE_RECORD(hftRecord, 1);

	IB_EXIT("sa_HFTBcamOverrideRecord_Set", VSTATUS_OK);
	return(VSTATUS_OK);
}

Status_t
sa_HFTBcamOverrideRecord_GetTable(Mai_t *maip, uint32_t *records) {
	uint8_t		*data;
	uint32_t	bytes;
	int 		e;
	Node_t		*nodep;
	STL_SA_MAD	samad;
	Status_t	status;
	bool_t		checkLid;
	STL_LID		portZeroLid = 0;
	STL_HFT_DATA	*hft;
	int			lastEntrySet = -1;

	IB_ENTER("sa_HFTBcamOverrideRecord_GetTable", maip, *records, 0, 0);

	*records = 0;
	data = sa_data;
	bytes = Calculate_Padding(sizeof(STL_HIERARCHICAL_BCAM_OVERRIDE_RECORD));

	//
	//  Verify the size of the data received for the request
	//
	if ( maip->datasize-sizeof(STL_SA_MAD_HEADER) < sizeof(STL_HIERARCHICAL_BCAM_OVERRIDE_RECORD) ) {
		IB_LOG_ERROR_FMT(__func__,
			"invalid MAD length; size of STL_HIERARCHICAL_BCAM_OVERRIDE_RECORD[%"PRISZT"], datasize[%d]",
			sizeof(STL_HIERARCHICAL_BCAM_OVERRIDE_RECORD), (int)(maip->datasize-sizeof(STL_SA_MAD_HEADER)));
		maip->base.status = MAD_STATUS_SA_REQ_INVALID;
		IB_EXIT("sa_HFTBcamOverrideRecord_GetTable", MAD_STATUS_SA_REQ_INVALID);
		return (MAD_STATUS_SA_REQ_INVALID);
	}

	BSWAPCOPY_STL_SA_MAD((STL_SA_MAD*)maip->data, &samad, sizeof(STL_HIERARCHICAL_BCAM_OVERRIDE_RECORD));

	checkLid = (samad.header.mask & STL_HFT_OVERRIDE_RECORD_COMP_LID);
	if (checkLid) {
		portZeroLid = ntoh32(((STL_HIERARCHICAL_BCAM_OVERRIDE_RECORD*)samad.data)->RID.LID);
		samad.header.mask ^= STL_HFT_OVERRIDE_RECORD_COMP_LID;
	}

	//
	//	Create the template mask for the lookup.
	//
	status = sa_create_template_mask(maip->base.aid, samad.header.mask);
	if (status != VSTATUS_OK) {
		IB_EXIT("sa_HFTBcamOverrideRecord_GetTable", status);
		return(status);
	}

	//
	//  Load the HFTBcamOverrideRecords in the sa_data response
	//
	(void)vs_rdlock(&old_topology_lock);

	if (checkLid) {
		if (sm_find_node_and_port_lid(&old_topology, portZeroLid, &nodep) != NULL) {
			if (nodep->nodeInfo.NodeType != NI_TYPE_SWITCH) goto done;
			if (nodep->switchInfo.RoutingMode.Enabled != STL_ROUTE_HIERARCHICAL) goto done;
			for (hft = nodep->hft[STL_HFT_BCAM_OVERRIDE_DATA]; hft; hft=hft->next) {
				for (e=0; e<hft->TableSize; e=lastEntrySet+1) {
					if ((status = sa_check_len(data, sizeof(STL_HIERARCHICAL_BCAM_OVERRIDE_RECORD), bytes)) != VSTATUS_OK) {
						maip->base.status = MAD_STATUS_SA_NO_RESOURCES;
						IB_LOG_ERROR_FMT( "sa_HFTBcamOverrideRecord_GetTable",
				   			"Reached size limit at %d records", *records);
						goto done;
					}
					if ((status = sa_HFTBcamOverrideRecord_Set(data, nodep, hft, e, &lastEntrySet)) != VSTATUS_OK) {
						maip->base.status = MAD_STATUS_SA_NO_RESOURCES;
						goto done;
					}
					if (lastEntrySet > -1 || e==0)
						(void)sa_template_test_mask(samad.header.mask, samad.data, &data, 
							sizeof(STL_HIERARCHICAL_BCAM_OVERRIDE_RECORD), bytes, records);
					if (lastEntrySet == -1) break;
				}
			}
		}
	} else {
		for_all_switch_nodes(&old_topology, nodep) {
			if (nodep->switchInfo.RoutingMode.Enabled != STL_ROUTE_HIERARCHICAL) {
				continue;
			}
			for (hft = nodep->hft[STL_HFT_BCAM_OVERRIDE_DATA]; hft; hft=hft->next) {
				for (e=0; e<hft->TableSize; e=lastEntrySet+1) {
					if ((status = sa_check_len(data, sizeof(STL_HIERARCHICAL_BCAM_OVERRIDE_RECORD), bytes)) != VSTATUS_OK) {
						maip->base.status = MAD_STATUS_SA_NO_RESOURCES;
						IB_LOG_ERROR_FMT( "sa_HFTBcamOverrideRecord_GetTable",
				   			"Reached size limit at %d records", *records);
						goto done;
					}
					if ((status = sa_HFTBcamOverrideRecord_Set(data, nodep, hft, e, &lastEntrySet)) != VSTATUS_OK) {
						maip->base.status = MAD_STATUS_SA_NO_RESOURCES;
						goto done;
					}
					if (lastEntrySet > -1 || e==0)
						(void)sa_template_test_mask(samad.header.mask, samad.data, &data, 
							sizeof(STL_HIERARCHICAL_BCAM_OVERRIDE_RECORD), bytes, records);
					if (lastEntrySet == -1) break;
				}
			}
		}
	}

done:
	(void)vs_rwunlock(&old_topology_lock);

	IB_EXIT("sa_HFTBcamOverrideRecord_GetTable", status);
	return(status);
}
