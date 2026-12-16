/* BEGIN_ICS_COPYRIGHT2 ****************************************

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

** END_ICS_COPYRIGHT2   ****************************************/

/* [ICS VERSION STRING: unknown] */

#include <stdlib.h>
#include <stdio.h>
#include <sys/types.h>
#include <string.h>
#include <errno.h>

#define OPAMGT_PRIVATE 1

#include "iba/stl_sd.h"
#include "iba/stl_sa_priv.h"
#include "ib_mad.h"
#include "ib_sm_priv.h"
#include "ib_generalServices.h"
#include "ib_utils_openib.h"
#include "opamgt_sa_priv.h"
#include <infiniband/umad.h>


#define STL_TRACE_RECORD_COMP_ENCRYPT_MASK       0x55555555
#define PATHRECORD_NUMBPATH				32		// max to request given 2 guids

#define OMGT_NUM_MGMT_CLASSES 4

/* TBD get from libibt? */
static const char * const MadInvalidFieldText[] = {
	"Valid Field",	// should not be used below
	"Unsupported Class or Version",
	"Unsupported Method",
	"Unsupported Method/Attribute Combination",
	"Reserved Invalid Field 4",
	"Reserved Invalid Field 5",
	"Reserved Invalid Field 6",
	"Invalid Attribute or Attribute Modifier"
};

/* upper 8 bits of MAD_STATUS_SA_* fields from ib_sa_records.h */
static const char* const SdSAStatusText[] = {
	"Success",	// not used by code below
	"Insufficient SA Resources",
	"Invalid SA Request",
	"No SA Records",
	"Too Many SA Records",
	"Invalid GID in SA Request",
	"Insufficient Components in SA Request"
};

static const QueryInputString_t InputTypeStringValuePair[] = {
	{ InputTypeNoInput,                "InputTypeNoInput" },
	{ InputTypeNodeType,               "InputTypeNodeType" },
	{ InputTypeSystemImageGuid,        "InputTypeSystemImageGuid" },
	{ InputTypeNodeGuid,               "InputTypeNodeGuid" },
	{ InputTypePortGuid,               "InputTypePortGuid" },
	{ InputTypePortGid,                "InputTypePortGid" },
	{ InputTypeMcGid,                  "InputTypeMcGid" },
	{ InputTypePortGuidPair,           "InputTypePortGuidPair" },
	{ InputTypeGidPair,                "InputTypeGidPair" },
	{ InputTypePathRecord,             "InputTypePathRecord" },
	{ InputTypePathRecordNetworkOrder, "InputTypePathRecordNetworkOrder" },
	{ InputTypeLid,                    "InputTypeLid" },
	{ InputTypePKey,                   "InputTypePKey" },
	{ InputTypeSL,                     "InputTypeSL" },
	{ InputTypeIndex,                  "InputTypeIndex" },
	{ InputTypeServiceId,              "InputTypeServiceId" },
	{ InputTypeNodeDesc,               "InputTypeNodeDesc" },
	{ InputTypeServiceRecord,          "InputTypeServiceRecord" },
	{ InputTypeMcMemberRecord,         "InputTypeMcMemberRecord" },
	{ InputTypePortGuidList,           "InputTypePortGuidList" },
	{ InputTypeGidList,                "InputTypeGidList" },
	{ InputTypeMultiPathRecord,        "InputTypeMultiPathRecord" },
	{ InputTypeSourceGid,              "InputTypeSourceGid" },

	{ InputTypeStlLidInternal,         "InputTypeStlLidInternal" },
	{ InputTypeDeviceGroup,            "InputTypeDeviceGroup" },
	{ InputTypeLinkCondition,          "InputTypeLinkCondition" },
	{ InputTypeNoInput, NULL } // {0, NULL} Must be the last element to terminate the Map
};
const char* iba_sd_query_input_type_msg(QUERY_INPUT_TYPE code)
{
	int i;
	for (i = 0; InputTypeStringValuePair[i].inputTypeStr != NULL; i++) {
		if (InputTypeStringValuePair[i].inputType == code)
			return InputTypeStringValuePair[i].inputTypeStr;
	}
	return "Unknown Query Input Type";
}

static const QueryOutputString_t OutputTypeStringValuePair[] = {
	/* SA query results */
	{ OutputTypeSystemImageGuid,            "OutputTypeSystemImageGuid" },
	{ OutputTypeNodeGuid,                   "OutputTypeNodeGuid" },
	{ OutputTypePortGuid,                   "OutputTypePortGuid" },
	{ OutputTypeLid,                        "OutputTypeLid" },
	{ OutputTypeGid,                        "OutputTypeGid" },
	{ OutputTypeNodeDesc,                   "OutputTypeNodeDesc" },
	{ OutputTypePathRecord,                 "OutputTypePathRecord" },
	{ OutputTypePathRecordNetworkOrder,     "OutputTypePathRecordNetworkOrder" },
	{ OutputTypeNodeRecord,                 "OutputTypeNodeRecord" },
	{ OutputTypePortInfoRecord,             "OutputTypePortInfoRecord" },
	{ OutputTypeSMInfoRecord,               "OutputTypeSMInfoRecord" },
	{ OutputTypeLinkRecord,                 "OutputTypeLinkRecord" },
	{ OutputTypeServiceRecord,              "OutputTypeServiceRecord" },
	{ OutputTypeMcMemberRecord,             "OutputTypeMcMemberRecord" },
	{ OutputTypeInformInfoRecord,           "OutputTypeInformInfoRecord" },
	{ OutputTypeTraceRecord,                "OutputTypeTraceRecord" },
	{ OutputTypeSwitchInfoRecord,           "OutputTypeSwitchInfoRecord" },
	{ OutputTypeLinearFDBRecord,            "OutputTypeLinearFDBRecord" },
	{ OutputTypeRandomFDBRecord,            "OutputTypeRandomFDBRecord" },
	{ OutputTypeMCastFDBRecord,             "OutputTypeMCastFDBRecord" },
	{ OutputTypeVLArbTableRecord,           "OutputTypeVLArbTableRecord" },
	{ OutputTypePKeyTableRecord,            "OutputTypePKeyTableRecord" },
	{ OutputTypeVfInfoRecord,               "OutputTypeVfInfoRecord" },
	{ OutputTypeClassPortInfo,              "OutputTypeClassPortInfo" },

	/* PA query results */
	{ OutputTypePaRecord,                   "OutputTypePaRecord" },
	{ OutputTypePaTableRecord,              "OutputTypePaTableRecord" },

	/* New STL SA Types */
	{ OutputTypeStlNodeRecord,              "OutputTypeStlNodeRecord" },
	{ OutputTypeStlNodeDesc,                "OutputTypeStlNodeDesc" },
	{ OutputTypeStlPortInfoRecord,          "OutputTypeStlPortInfoRecord" },
	{ OutputTypeStlSwitchInfoRecord,        "OutputTypeStlSwitchInfoRecord" },
	{ OutputTypeStlPKeyTableRecord,         "OutputTypeStlPKeyTableRecord" },
	{ OutputTypeStlSLSCTableRecord,         "OutputTypeStlSLSCTableRecord" },
	{ OutputTypeStlSMInfoRecord,            "OutputTypeStlSMInfoRecord" },
	{ OutputTypeStlLinearFDBRecord,         "OutputTypeStlLinearFDBRecord" },
	{ OutputTypeStlVLArbTableRecord,        "OutputTypeStlVLArbTableRecord" },
	{ OutputTypeStlLid,                     "OutputTypeStlLid" },
	{ OutputTypeStlMCastFDBRecord,          "OutputTypeStlMCastFDBRecord" },
	{ OutputTypeStlLinkRecord,              "OutputTypeStlLinkRecord" },
	{ OutputTypeStlSystemImageGuid,         "OutputTypeStlSystemImageGuid" },
	{ OutputTypeStlPortGuid,                "OutputTypeStlPortGuid" },
	{ OutputTypeStlNodeGuid,                "OutputTypeStlNodeGuid" },
	{ OutputTypeStlInformInfoRecord,        "OutputTypeStlInformInfoRecord" },
	{ OutputTypeStlVfInfoRecord,            "OutputTypeStlVfInfoRecord" },
	{ OutputTypeStlTraceRecord,             "OutputTypeStlTraceRecord" },
	{ OutputTypeStlQuarantinedNodeRecord,   "OutputTypeStlQuarantinedNodeRecord" },
	{ OutputTypeStlCongInfoRecord,          "OutputTypeStlCongInfoRecord" },
	{ OutputTypeStlSwitchCongRecord,        "OutputTypeStlSwitchCongRecord" },
	{ OutputTypeStlSwitchPortCongRecord,    "OutputTypeStlSwitchPortCongRecord" },
	{ OutputTypeStlHFICongRecord,           "OutputTypeStlHFICongRecord" },
	{ OutputTypeStlHFICongCtrlRecord,       "OutputTypeStlHFICongCtrlRecord" },
	{ OutputTypeStlBufCtrlTabRecord,        "OutputTypeStlBufCtrlTabRecord" },
	{ OutputTypeStlCableInfoRecord,         "OutputTypeStlCableInfoRecord" },
	{ OutputTypeStlPortGroupRecord,         "OutputTypeStlPortGroupRecord" },
	{ OutputTypeStlPortGroupFwdRecord,      "OutputTypeStlPortGroupFwdRecord" },
	{ OutputTypeStlSCSLTableRecord,         "OutputTypeStlSCSLTableRecord" },
	{ OutputTypeStlSCVLtTableRecord,        "OutputTypeStlSCVLtTableRecord" },
	{ OutputTypeStlSCVLntTableRecord,       "OutputTypeStlSCVLntTableRecord" },
	{ OutputTypeStlSCSCTableRecord,         "OutputTypeStlSCSCTableRecord" },
	{ OutputTypeStlClassPortInfo,           "OutputTypeStlClassPortInfo" },
	{ OutputTypeStlFabricInfoRecord,        "OutputTypeStlFabricInfoRecord" },
	{ OutputTypeStlBwArbTableRecord,        "OutputTypeStlBwArbTableRecord" },
	{ OutputTypeStlSCVLrTableRecord,        "OutputTypeStlSCVLrTableRecord" },
	{ OutputTypeStlSwitchCongExchRecord,    "OutputTypeStlSwitchCongExchRecord" },
	{ OutputTypeStlHfiCongControlExchRecord,"OutputTypeStlHfiCongControlExchRecord"},
	{ OutputTypeStlHftRecord,               "OutputTypeStlHftRecord" },
	{ OutputTypeStlDeviceGroupNameRecord,   "OutputTypeStlDeviceGroupNameRecord" },
	{ OutputTypeStlDeviceGroupMemberRecord, "OutputTypeStlDeviceGroupMemberRecord" },
	{ OutputTypeStlDeviceTreeMemberRecord,  "OutputTypeStlDeviceTreeMemberRecord" },
	{ OutputTypeStlHftControlRecord,        "OutputTypeStlHftControlRecord" },
	{ OutputTypeStlHftTableSelectRecord,    "OutputTypeStlHftTableSelectRecord" },
	{ OutputTypeStlHftTableControlRecord,   "OutputTypeStlHftTableControlRecord" },
	{ OutputTypeStlHftOverrideRecord,       "OutputTypeStlHftOverrideRecord" },
	{ OutputTypeStlHftBcamOverrideRecord,   "OutputTypeStlHftBcamOverrideRecord" },
	{ OutputTypeStlSwitchCostRecord,        "OutputTypeStlSwitchCostRecord" },

	{ OutputTypeStlSitSCVLtTableRecord,     "OutputTypeStlSitSCVLtTableRecord" },
	{ OutputTypeStlVirtualizationInfoRecord, "OutputTypeStlVirtualizationInfoRecord" },
	{ OutputTypeStlVNodeRecord,              "OutputTypeStlVNodeRecord" },
	{ OutputTypeStlVPortInfoRecord,          "OutputTypeStlVPortInfoRecord" },
	{ OutputTypeStlVPortGUIDInfoRecord,      "OutputTypeStlVPortGUIDInfoRecord" },
	{ OutputTypeStlVPortPartitionTableRecord, "OutputTypeStlVPortPartitionTableRecord" },
	{ OutputTypeStlVLid,                     "OutputTypeStlVLid" },
	{ OutputTypeSystemImageGuid, NULL } // {0, NULL} Must be the last element to terminate the Map
};
const char* iba_sd_query_result_type_msg(QUERY_RESULT_TYPE code)
{
	int i;
	for (i = 0; OutputTypeStringValuePair[i].outputTypeStr != NULL; i++) {
		if (OutputTypeStringValuePair[i].outputType == code)
			return OutputTypeStringValuePair[i].outputTypeStr;
	}
	return "Unknown Query Result Type";
}

const char* iba_mad_status_msg(MAD_STATUS madStatus)
{
	if (madStatus.AsReg16 == MAD_STATUS_SUCCESS)
		return "Success";
	else if (madStatus.S.Busy)
		return "Busy";
	else if (madStatus.S.RedirectRqrd)
		return "Redirection Required";
	else if (madStatus.S.InvalidField)
		return MadInvalidFieldText[madStatus.S.InvalidField];
	else if (madStatus.S.ClassSpecific)
		return "Class Specific Status";
	else
		return "Unknown Mad Status";
}

// this function is useful when we have DR.s.Status which is a 15 bit bitfield
const char* iba_mad_status_msg2(uint16 madStatus)
{
	MAD_STATUS mad_status;

	mad_status.AsReg16 = madStatus;
	return iba_mad_status_msg(mad_status);
}

const char* iba_sd_mad_status_msg(uint32 code)
{
	// this is a little more complex than most due to bitfields and reserved
	// values
	MAD_STATUS madStatus;

	madStatus.AsReg16 = code; // ignore reserved bits in Sd MadStatus
	if (code == MAD_STATUS_SUCCESS || (code & 0xff))
		return iba_mad_status_msg(madStatus);	// standard mad status fields
	else {
		code = madStatus.S.ClassSpecific;	// SA specific status code field
		if (code >= (unsigned)(sizeof(SdSAStatusText)/sizeof(char*)))
			return "Unknown SA Mad Status";
		else
			return SdSAStatusText[code];
	}
}

/**
 * Common actions related to the query of the SA
 *  
 * @param pSA            pointer to the SA query message
 * @param ppRsp          pointer to the address of the SA query 
 *  					 response
 * @param record_size    Size of the record being queried.
 * @param ppQR           pointer to the address of the response 
 *  					 values
 * @param port           port opened by omgt_open_port_* 
 *  
 * @return          0 if success, else error code (FSTATUS)
 */
static FSTATUS sa_query_common(SA_MAD * pSA, SA_MAD **ppRsp, uint32_t record_size,
	PQUERY_RESULT_VALUES *ppQR, struct omgt_port *port)
{
	FSTATUS    fstatus = FSUCCESS;
	MAD_STATUS madStatus = {0};
	size_t     length = 0;
	uint32_t   cnt = 0;
	uint32_t   memsize;
	struct omgt_mad_addr addr = {0};

	DBG_ENTER_FUNC(port);

	/* If port is In-Band, set up addr */
	if (!port->is_oob_enabled) {
		uint8_t port_state;
		(void)omgt_port_get_port_state(port, &port_state);
		if (port_state != PortStateActive) {
			OMGT_OUTPUT_ERROR(port, "Local port not Active!\n");
			return FINVALID_STATE;
		}
		(void)omgt_port_get_port_sm_lid(port, &addr.lid);
		(void)omgt_port_get_port_sm_sl(port, &addr.sl);
		addr.qpn = 1;
		addr.qkey = QP1_WELL_KNOWN_Q_KEY;
		addr.pkey = OMGT_DEFAULT_PKEY;
	}

	// Default the parameters to failed state.
	*ppQR = NULL;
	*ppRsp= NULL;

	// If the port is In-Band, use the correct PKEY.
	// Should attempt to use full mgmt if available,
	// which is default case above.
	if (!port->is_oob_enabled && omgt_find_pkey(port, 0xffff) < 0) {
		// No full mgmt pkey available on this node.
		switch (pSA->common.AttributeID) {
        case SA_ATTRIB_PORTINFO_RECORD:
            if (pSA->common.BaseVersion != IB_BASE_VERSION) {
                fstatus = FPROTECTION;
                goto done;
            }
			// fall through
		case SA_ATTRIB_PATH_RECORD:
		case SA_ATTRIB_MULTIPATH_RECORD:
		case SA_ATTRIB_NODE_RECORD:
		case SA_ATTRIB_INFORM_INFO:
		case SA_ATTRIB_INFORM_INFO_RECORD:
		case SA_ATTRIB_NOTICE:
		case SA_ATTRIB_SERVICE_RECORD:
		case SA_ATTRIB_MCMEMBER_RECORD:
		case SA_ATTRIB_CLASS_PORT_INFO:
		case STL_SA_ATTR_VF_INFO_RECORD:
			// These attributes can use limited mgmt pkey, if available.
			if (omgt_find_pkey(port, 0x7fff) >= 0) {
				addr.pkey = 0x7fff;
				break;
			}
			// fall through
		default:
			// Unable to make such a query.
			// Must be full or limited mgmt, and we do not have proper pkey in our tables.
			fstatus = FPROTECTION;
			goto done;
		}
	}

	/* Set a short timeout for class port info as these queries will always be
	 * a small constant size.
	 */
	int timeout;
	if (pSA->common.AttributeID == SA_ATTRIB_CLASS_PORT_INFO && port->sa_service_state != OMGT_SERVICE_STATE_OPERATIONAL) {
		timeout = 250; //250 ms
	} else {
		timeout = port->ms_timeout;
	}

	BSWAP_SA_HDR (&pSA->SaHdr);
	BSWAP_MAD_HEADER((MAD*)pSA);

	fstatus = omgt_send_recv_mad_alloc(port, (uint8_t *)pSA, record_size + sizeof(MAD_COMMON) + sizeof(SA_MAD_HDR),
		&addr, (uint8_t **)ppRsp, &length, timeout, port->retry_count);

	if (fstatus != FSUCCESS) {
		OMGT_DBGPRINT(port, "Query SA failed to send: %d\n", fstatus);
		goto done;
	}
	/* Check if MAD header is present */
	if (length < sizeof(MAD_COMMON)) {
		OMGT_DBGPRINT(port, "Query SA: Failed to receive packet: length (%zu) less than sizeof(MAD_COMMON) (%zu)\n",
			length, sizeof(MAD_COMMON));
		fstatus = FNOT_FOUND;
		goto done;
	}
	BSWAP_MAD_HEADER((MAD*)(*ppRsp));
	MAD_GET_STATUS((*ppRsp), &madStatus);
	port->sa_mad_status = madStatus.AsReg16;

	/* Check if SA Header is present */
	if (length < IBA_SUBN_ADM_HDRSIZE) {
		OMGT_DBGPRINT(port, "Query SA: Failed to receive packet: length (%zu) less than IBA_SUBN_ADM_HDRSIZE (%u)\n",
			length, IBA_SUBN_ADM_HDRSIZE);
		fstatus = FNOT_FOUND;
		goto done;
	}
	BSWAP_SA_HDR (&(*ppRsp)->SaHdr);

	// dump of SA header for debug
	OMGT_DBGPRINT(port, " SA Header\n");
	OMGT_DBGPRINT(port, " length %zu (0x%zx) vs IBA_SUBN_ADM_HDRSIZE %d\n",
		length, length, IBA_SUBN_ADM_HDRSIZE);
	OMGT_DBGPRINT(port, " SmKey (0x%016"PRIx64")\n", (*ppRsp)->SaHdr.SmKey);
	OMGT_DBGPRINT(port, " AttributeOffset %u (0x%x) : in bytes: %u\n",
		(*ppRsp)->SaHdr.AttributeOffset, (*ppRsp)->SaHdr.AttributeOffset,
		((*ppRsp)->SaHdr.AttributeOffset * 8));
	OMGT_DBGPRINT(port, " Reserved (0x%x)\n", (*ppRsp)->SaHdr.Reserved);
	OMGT_DBGPRINT(port, " ComponentMask (0x%016"PRIx64")\n", (*ppRsp)->SaHdr.ComponentMask);

	// if no records IBTA 1.2.1 says AttributeOffset should be 0
	if ((*ppRsp)->common.mr.AsReg8 == SUBN_ADM_GET_RESP) {
		cnt = 1; /* Count is always 1 for a GET(). */
	} else if ((*ppRsp)->SaHdr.AttributeOffset) {
		/* Count is data length / attribute offset. */
		cnt = (int)((length - IBA_SUBN_ADM_HDRSIZE) /
					((*ppRsp)->SaHdr.AttributeOffset * sizeof(uint64)));
	} else {
		cnt = 0;
	}

	OMGT_DBGPRINT(port, "Record count is %d\n", cnt);

	// If the command was not successful (mad status is not 0)
	// Change overall return status to failed.
	// Fill in the result pointer so the caller can evaluate the return mad status.
	if (madStatus.AsReg16!=0) {
		OMGT_DBGPRINT(port, "Query SA failed: Mad status is 0x%x: %s\n",
			madStatus.AsReg16, iba_sd_mad_status_msg(madStatus.AsReg16));
	}

	// Query result is the size of one of the IBACCESS expected data types.
	// Multiply that size by the count of records we got back.
	// Add to that size, the size of the size of the query response struct.
	memsize  = record_size * cnt;
	memsize += sizeof (uint32_t); 
	memsize += sizeof (QUERY_RESULT_VALUES);

	// ResultDataSize should be 0 when status is not successful and no data is returned
	*ppQR = MemoryAllocate2AndClear(memsize, IBA_MEM_FLAG_PREMPTABLE, OMGT_MEMORY_TAG);
	if (!(*ppQR)) {
		fstatus = FINSUFFICIENT_MEMORY;
		OMGT_DBGPRINT(port, "Query SA failed to allocate result: %d\n", fstatus);
		goto done;
	}

	(*ppQR)->Status = fstatus;
	(*ppQR)->MadStatus = madStatus.AsReg16;
	(*ppQR)->ResultDataSize = record_size * cnt;
	*((uint32_t*)((*ppQR)->QueryResult)) = cnt;

done:
	if (fstatus != FSUCCESS) {
		if (*ppRsp!=NULL) {
			free (*ppRsp);
			*ppRsp = NULL;
		}
	}

	DBG_EXIT_FUNC(port);
	return (fstatus);
}

/**
 * Fill in the query node info
 *  
 * @param pSA           pointer to the MAD header
 * @param pQuery        pointer to the query message
 *  
 * @return          0 if success, else error code (FSTATUS)
 */
static FSTATUS fillInNodeRecord(SA_MAD * pSA, POMGT_QUERY pQuery)
{
	STL_NODE_RECORD *pNR = NULL;

	if ((pSA==NULL) || (pQuery==NULL)) {
		return (FERROR);
	}

	MAD_SET_ATTRIB_ID(pSA, STL_SA_ATTR_NODE_RECORD);
	pNR = (STL_NODE_RECORD *)pSA->Data;
	pNR->Reserved = 0;

	switch (pQuery->InputType) {
	case InputTypeNoInput:     
		pSA->SaHdr.ComponentMask = 0;
		break;
	case InputTypeLid:           
		pSA->SaHdr.ComponentMask = STL_NODE_RECORD_COMP_LID;
		pNR->RID.LID = pQuery->InputValue.NodeRecord.Lid;
		break;
	case InputTypePortGuid:
		pSA->SaHdr.ComponentMask = STL_NODE_RECORD_COMP_PORTGUID;
		pNR->NodeInfo.PortGUID = pQuery->InputValue.NodeRecord.PortGUID;
		break;
	case InputTypeNodeType:
		pSA->SaHdr.ComponentMask = STL_NODE_RECORD_COMP_NODETYPE;
		pNR->NodeInfo.NodeType = pQuery->InputValue.NodeRecord.NodeType;
		break;
	case InputTypeSystemImageGuid:
		pSA->SaHdr.ComponentMask = STL_NODE_RECORD_COMP_SYSIMAGEGUID;
		pNR->NodeInfo.SystemImageGUID = pQuery->InputValue.NodeRecord.SystemImageGUID;
		break;
	case InputTypeNodeGuid:
		pSA->SaHdr.ComponentMask = STL_NODE_RECORD_COMP_NODEGUID;
		pNR->NodeInfo.NodeGUID = pQuery->InputValue.NodeRecord.SystemImageGUID;
		break;
	case InputTypeNodeDesc:
		pSA->SaHdr.ComponentMask = STL_NODE_RECORD_COMP_NODEDESC;
		memcpy(pNR->NodeDesc.NodeString, pQuery->InputValue.NodeRecord.NodeDesc,
			STL_NODE_DESCRIPTION_ARRAY_SIZE);
		break;
	default:
		fprintf(stderr, "Query not supported in OFED: Input=%s(%d), Output=%s(%d)\n",
				iba_sd_query_input_type_msg(pQuery->InputType),
				pQuery->InputType,
				iba_sd_query_result_type_msg(pQuery->OutputType),
				pQuery->OutputType);
		return(FINVALID_PARAMETER);
	}

	BSWAP_STL_NODE_RECORD(pNR);

	return(FSUCCESS);
}

/**
 * Fill in node IB info
 *  
 * @param pSA           pointer to the mad header
 * @param pQuery        pointer to the query message
 *  
 * @return          0 if success, else error code (FSTATUS)
 */
static FSTATUS fillInIbNodeRecord(SA_MAD * pSA, POMGT_QUERY pQuery)
{
	IB_NODE_RECORD *pNR = NULL;

	if ((pSA==NULL) || (pQuery==NULL)) {
		return (FERROR);
	}

	MAD_SET_ATTRIB_ID(pSA, SA_ATTRIB_NODE_RECORD);
	pNR = (IB_NODE_RECORD *)pSA->Data;

	switch (pQuery->InputType) {
	case InputTypeNoInput:     
		pSA->SaHdr.ComponentMask = 0;
		break;
	case InputTypeLid:           
		pSA->SaHdr.ComponentMask = IB_NODE_RECORD_COMP_LID;
		pNR->RID.s.LID = pQuery->InputValue.IbNodeRecord.Lid;
		break;
	case InputTypePortGuid:
		pSA->SaHdr.ComponentMask = IB_NODE_RECORD_COMP_PORTGUID;
        pNR->NodeInfoData.PortGUID = pQuery->InputValue.IbNodeRecord.PortGUID;
		break;
	case InputTypeNodeType:
		pSA->SaHdr.ComponentMask = IB_NODE_RECORD_COMP_NODETYPE;
		pNR->NodeInfoData.NodeType = pQuery->InputValue.IbNodeRecord.NodeType;
		break;
	case InputTypeSystemImageGuid:
		pSA->SaHdr.ComponentMask = IB_NODE_RECORD_COMP_SYSIMAGEGUID;
		pNR->NodeInfoData.SystemImageGUID = pQuery->InputValue.IbNodeRecord.SystemImageGUID;
		break;
	case InputTypeNodeGuid:
		pSA->SaHdr.ComponentMask = IB_NODE_RECORD_COMP_NODEGUID;
		pNR->NodeInfoData.NodeGUID = pQuery->InputValue.IbNodeRecord.NodeGUID;
		break;
	case InputTypeNodeDesc:
		pSA->SaHdr.ComponentMask = IB_NODE_RECORD_COMP_NODEDESC;
		memcpy(pNR->NodeDescData.NodeString, pQuery->InputValue.IbNodeRecord.NodeDesc,
			STL_NODE_DESCRIPTION_ARRAY_SIZE);
		break;
	default:
		fprintf(stderr, "Query not supported in OFED: Input=%s(%d), Output=%s(%d)\n",
				iba_sd_query_input_type_msg(pQuery->InputType),
				pQuery->InputType,
				iba_sd_query_result_type_msg(pQuery->OutputType),
				pQuery->OutputType);
		return(FINVALID_PARAMETER);
	}

	BSWAP_IB_NODE_RECORD(pNR);

	return(FSUCCESS);
}

/**
 * Free the memory used in the query result
 *  
 * @param pQueryResult    pointer to the SA query result buffer
 *  
 * @return          none
 */
void omgt_free_query_result_buffer(IN void * pQueryResult)
{
	MemoryDeallocate(pQueryResult);
}


FSTATUS omgt_input_value_conversion(OMGT_QUERY *output_query, QUERY_INPUT_VALUE *old_query, IB_GID source_gid)
{
	switch ((int)output_query->OutputType) {
		/* InputTypeNoInput Only */
	case OutputTypeClassPortInfo:
	case OutputTypeStlClassPortInfo:
	case OutputTypeStlSMInfoRecord:
	case OutputTypeStlFabricInfoRecord:
	case OutputTypeStlQuarantinedNodeRecord:
	case OutputTypeStlDeviceGroupNameRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeNodeRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.IbNodeRecord.Lid = old_query->Lid;
			break;
		case InputTypePortGuid:
			output_query->InputValue.IbNodeRecord.PortGUID = old_query->Guid;
			break;
		case InputTypeNodeGuid:
			output_query->InputValue.IbNodeRecord.NodeGUID = old_query->Guid;
			break;
		case InputTypeSystemImageGuid:
			output_query->InputValue.IbNodeRecord.SystemImageGUID = old_query->Guid;
			break;
		case InputTypeNodeType:
			output_query->InputValue.IbNodeRecord.NodeType = old_query->TypeOfNode;
			break;
		case InputTypeNodeDesc:
			memcpy(output_query->InputValue.IbNodeRecord.NodeDesc,
				old_query->NodeDesc.Name, STL_NODE_DESCRIPTION_ARRAY_SIZE);
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlNodeRecord:
	case OutputTypeStlNodeDesc:
	case OutputTypeStlLid:
	case OutputTypeStlSystemImageGuid:
	case OutputTypeStlPortGuid:
	case OutputTypeStlNodeGuid:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.NodeRecord.Lid = old_query->Lid;
			break;
		case InputTypePortGuid:
			output_query->InputValue.NodeRecord.PortGUID = old_query->Guid;
			break;
		case InputTypeNodeGuid:
			output_query->InputValue.NodeRecord.NodeGUID = old_query->Guid;
			break;
		case InputTypeSystemImageGuid:
			output_query->InputValue.NodeRecord.SystemImageGUID = old_query->Guid;
			break;
		case InputTypeNodeType:
			output_query->InputValue.NodeRecord.NodeType = old_query->TypeOfNode;
			break;
		case InputTypeNodeDesc:
			memcpy(output_query->InputValue.NodeRecord.NodeDesc,
				old_query->NodeDesc.Name, STL_NODE_DESCRIPTION_ARRAY_SIZE);
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypePortInfoRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.IbPortInfoRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlPortInfoRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.PortInfoRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlLinkRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.LinkRecord.Lid = old_query->Lid;
			break;
		case InputTypeLinkCondition:
			output_query->InputValue.LinkRecord.LinkConditionMask = old_query->LinkConditionMask;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlSwitchInfoRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.SwitchInfoRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypePathRecord:
	case OutputTypePathRecordNetworkOrder:
		switch (output_query->InputType) {
		case InputTypeNoInput:
			/* SourceGid is a new field for this InputType */
			if (source_gid.AsReg64s.H == 0 || source_gid.AsReg64s.L == 0) return FERROR;
			output_query->InputValue.IbPathRecord.SourceGid = source_gid;
			break;
		case InputTypePKey:
			output_query->InputValue.IbPathRecord.PKey.PKey = old_query->PKey;
			/* SourceGid is a new field for this InputType */
			if (source_gid.AsReg64s.H == 0 || source_gid.AsReg64s.L == 0) return FERROR;
			output_query->InputValue.IbPathRecord.PKey.SourceGid = source_gid;
			break;
		case InputTypeSL:
			output_query->InputValue.IbPathRecord.SL.SL = old_query->SL;
			/* SourceGid is a new field for this InputType */
			if (source_gid.AsReg64s.H == 0 || source_gid.AsReg64s.L == 0) return FERROR;
			output_query->InputValue.IbPathRecord.SL.SourceGid = source_gid;
			break;
		case InputTypeServiceId:
			output_query->InputValue.IbPathRecord.ServiceId.ServiceId = old_query->ServiceId;
			/* SourceGid is a new field for this InputType */
			if (source_gid.AsReg64s.H == 0 || source_gid.AsReg64s.L == 0) return FERROR;
			output_query->InputValue.IbPathRecord.ServiceId.SourceGid = source_gid;
			break;
		case InputTypePortGuid:
			output_query->InputValue.IbPathRecord.PortGuid.DestPortGuid =
				old_query->Guid;
			/* SourcePortGuid is a new field for this InputType */
			if (source_gid.Type.Global.InterfaceID == 0) return FERROR;
			output_query->InputValue.IbPathRecord.PortGuid.SourcePortGuid =
				source_gid.Type.Global.InterfaceID;
			/* SharedSubnetPrefix is new field for this InputType */
			if (source_gid.Type.Global.SubnetPrefix == 0) return FERROR;
			output_query->InputValue.IbPathRecord.PortGuid.SharedSubnetPrefix =
				source_gid.Type.Global.SubnetPrefix;
			break;
		case InputTypePortGuidPair:
			output_query->InputValue.IbPathRecord.PortGuidPair.SourcePortGuid =
				old_query->PortGuidPair.SourcePortGuid;
			output_query->InputValue.IbPathRecord.PortGuidPair.DestPortGuid =
				old_query->PortGuidPair.DestPortGuid;
			/* SharedSubnetPrefix is new field for this InputType */
			if (source_gid.Type.Global.SubnetPrefix == 0) return FERROR;
			output_query->InputValue.IbPathRecord.PortGuidPair.SharedSubnetPrefix =
				source_gid.Type.Global.SubnetPrefix;
			break;
		case InputTypePortGid:
			output_query->InputValue.IbPathRecord.PortGid.DestGid =
				old_query->Gid;
			/* SourceGid is a new field for this InputType */
			if (source_gid.AsReg64s.H == 0 || source_gid.AsReg64s.L == 0) return FERROR;
			output_query->InputValue.IbPathRecord.PortGid.SourceGid = source_gid;
			break;
		case InputTypeGidPair:
			output_query->InputValue.IbPathRecord.GidPair.DestGid =
				old_query->GidPair.DestGid;
			output_query->InputValue.IbPathRecord.GidPair.SourceGid =
				old_query->GidPair.SourceGid;
			break;
		case InputTypeLid:
			output_query->InputValue.IbPathRecord.Lid.DLid =
				old_query->Lid;
			/* SourceGid is a new field for this InputType */
			if (source_gid.AsReg64s.H == 0 || source_gid.AsReg64s.L == 0) return FERROR;
			output_query->InputValue.IbPathRecord.Lid.SourceGid = source_gid;
			break;
		case InputTypePathRecord:
		case InputTypePathRecordNetworkOrder:
			output_query->InputValue.IbPathRecord.PathRecord.ComponentMask =
				old_query->PathRecordValue.ComponentMask;
			output_query->InputValue.IbPathRecord.PathRecord.PathRecord =
				old_query->PathRecordValue.PathRecord;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlTraceRecord:
		switch (output_query->InputType) {
		case InputTypePathRecord:
			output_query->InputValue.TraceRecord.PathRecord.ComponentMask =
				old_query->PathRecordValue.ComponentMask;
			output_query->InputValue.TraceRecord.PathRecord.PathRecord =
				old_query->PathRecordValue.PathRecord;
			break;
		case InputTypePortGuid:
			output_query->InputValue.TraceRecord.PortGuid.DestPortGuid =
				old_query->Guid;
			/* SourcePortGuid is a new field for this InputType */
			if (source_gid.Type.Global.InterfaceID == 0) return FERROR;
			output_query->InputValue.TraceRecord.PortGuid.SourcePortGuid =
				source_gid.Type.Global.InterfaceID;
			/* SharedSubnetPrefix is new field for this InputType */
			if (source_gid.Type.Global.SubnetPrefix == 0) return FERROR;
			output_query->InputValue.TraceRecord.PortGuid.SharedSubnetPrefix =
				source_gid.Type.Global.SubnetPrefix;
			break;
		case InputTypePortGuidPair:
			output_query->InputValue.TraceRecord.PortGuidPair.SourcePortGuid =
				old_query->PortGuidPair.SourcePortGuid;
			output_query->InputValue.TraceRecord.PortGuidPair.DestPortGuid =
				old_query->PortGuidPair.DestPortGuid;
			/* SharedSubnetPrefix is new field for this InputType */
			if (source_gid.Type.Global.SubnetPrefix == 0) return FERROR;
			output_query->InputValue.TraceRecord.PortGuidPair.SharedSubnetPrefix =
				source_gid.Type.Global.SubnetPrefix;
			break;
		case InputTypePortGid:
			output_query->InputValue.TraceRecord.PortGid.DestGid =
				old_query->Gid;
			/* SourceGid is new field for this InputType */
			if (source_gid.AsReg64s.H == 0 || source_gid.AsReg64s.L == 0) return FERROR;
			output_query->InputValue.TraceRecord.PortGid.SourceGid = source_gid;
			break;
		case InputTypeGidPair:
			output_query->InputValue.TraceRecord.GidPair.DestGid =
				old_query->GidPair.DestGid;
			output_query->InputValue.TraceRecord.GidPair.SourceGid =
				old_query->GidPair.SourceGid;
			break;
		case InputTypeLid:
			output_query->InputValue.TraceRecord.Lid.DLid =
				old_query->Lid;
			/* SourceGid is a new field for this InputType */
			if (source_gid.AsReg64s.H == 0 || source_gid.AsReg64s.L == 0) return FERROR;
			output_query->InputValue.TraceRecord.Lid.SourceGid = source_gid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeServiceRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypePortGid:
			output_query->InputValue.IbServiceRecord.ServiceGid = old_query->Gid;
			break;
		case InputTypeServiceId:
			output_query->InputValue.IbServiceRecord.ServiceId = old_query->ServiceId;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeMcMemberRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypePortGid:
			output_query->InputValue.IbMcMemberRecord.PortGid = old_query->Gid;
			break;
		case InputTypeMcGid:
			output_query->InputValue.IbMcMemberRecord.McGid = old_query->Gid;
			break;
		case InputTypeLid:
			output_query->InputValue.IbMcMemberRecord.Lid = old_query->Lid;
			break;
		case InputTypePKey:
			output_query->InputValue.IbMcMemberRecord.PKey = old_query->PKey;
			break;
                case InputTypeSL:
                        output_query->InputValue.IbMcMemberRecord.SL = old_query->SL;
                        break;
	  	default: return FNOT_FOUND;
		}
		break;
	case OutputTypeInformInfoRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypePortGid:
			output_query->InputValue.IbInformInfoRecord.SubscriberGID = old_query->Gid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlInformInfoRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.StlInformInfoRecord.SubscriberLID = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlSCSCTableRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.ScScTableRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlSLSCTableRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.SlScTableRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlSCSLTableRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.ScSlTableRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlSCVLtTableRecord:
	case OutputTypeStlSCVLntTableRecord:
	case OutputTypeStlSCVLrTableRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.ScVlxTableRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlSitSCVLtTableRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.SitScVltTableRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlVirtualizationInfoRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.VirtInfoRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlVNodeRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.VNodeRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlVPortInfoRecord:
	case OutputTypeStlVLid:	/* VLid is derived from VPortInfoRecord */
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.VPortInfoRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlVPortGUIDInfoRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.VPortGUIDInfoRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlVPortPartitionTableRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.VPortPartitionTableRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlVLArbTableRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.VlArbTableRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlBwArbTableRecord:
		switch ((int)output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
		case InputTypeStlLidInternal:
			output_query->InputValue.BwArbTableRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlPKeyTableRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.PKeyTableRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlLinearFDBRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.LinFdbTableRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlHftRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.HftRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlHftControlRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.HftCtrlRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlHftTableSelectRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.HftTblSelRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlHftTableControlRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.HftTblCtrlRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlHftOverrideRecord:
	case OutputTypeStlHftBcamOverrideRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.HftOverrideRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlMCastFDBRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.McFdbTableRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlVfInfoRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypePKey:
			output_query->InputValue.VfInfoRecord.PKey = old_query->PKey;
			break;
		case InputTypeSL:
			output_query->InputValue.VfInfoRecord.SL = old_query->SL;
			break;
		case InputTypeServiceId:
			output_query->InputValue.VfInfoRecord.ServiceId = old_query->ServiceId;
			break;
		case InputTypeMcGid:
			output_query->InputValue.VfInfoRecord.McGid = old_query->Gid;
			break;
		case InputTypeIndex:
			output_query->InputValue.VfInfoRecord.vfIndex = old_query->vfIndex;
			break;
		case InputTypeNodeDesc:
			snprintf(output_query->InputValue.VfInfoRecord.vfName,
				STL_VFABRIC_NAME_LEN, "%s", old_query->NodeDesc.Name);
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlCongInfoRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.CongInfoRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlSwitchCongExchRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.SwCongExcgRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlHfiCongControlExchRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.HFICongControlExchgRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlSwitchTelemExchRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.SwTelemExcgRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlSwitchCongRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.SwCongRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlSwitchPortCongRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.SwPortCongRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlHFICongRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.HFICongRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlHFICongCtrlRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.HFICongCtrlRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlBufCtrlTabRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.BufCtrlTableRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlCableInfoRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.CableInfoRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlPortGroupRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.PortGroupRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlPortGroupFwdRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.PortGroupFwdRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlDeviceGroupMemberRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.DgGrpMemberRecord.Lid = old_query->Lid;
			break;
		case InputTypePortGuid:
			output_query->InputValue.DgGrpMemberRecord.Guid = old_query->Guid;
			break;
		case InputTypeNodeDesc:
			snprintf(output_query->InputValue.DgGrpMemberRecord.NodeDesc,
				STL_NODE_DESCRIPTION_ARRAY_SIZE, "%s", old_query->NodeDesc.Name);
			break;
		case InputTypeDeviceGroup:
			snprintf(output_query->InputValue.DgGrpMemberRecord.DeviceGroup,
				MAX_DG_NAME, "%s", old_query->NodeDesc.Name);
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlDeviceTreeMemberRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.DgTreeMemberRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	case OutputTypeStlSwitchCostRecord:
		switch (output_query->InputType) {
		case InputTypeNoInput: break;
		case InputTypeLid:
			output_query->InputValue.SwitchCostRecord.Lid = old_query->Lid;
			break;
		default: return FNOT_FOUND;
		}
		break;
	default: return FNOT_FOUND;
	}
	return FSUCCESS;
}



/**
 * Pose a query to the fabric, expect a response.
 *  
 * @param port           port opened by omgt_open_port_* 
 * @param pQuery         pointer to the query structure
 * @param ppQueryResult  pointer where the response will go 
 *  
 * @return          0 if success, else error code
 */
static FSTATUS omgt_query_sa_internal(struct omgt_port *port, OMGT_QUERY *pQuery,
	struct _QUERY_RESULT_VALUES **ppQueryResult)
{
	FSTATUS fstatus = FSUCCESS;
	QUERY_RESULT_VALUES  *pQR = NULL;
	SA_MAD                mad;
	SA_MAD               *pRsp = NULL;
	static uint32_t       trans_id = 1;
    int i;

	DBG_ENTER_FUNC(port);

	/* All fields are supposed to be zeroed out if they are not used. */
	memset(&mad,0,sizeof(mad));

	// Setup defaults
	memset( &mad, 0, sizeof(mad));
	MAD_SET_METHOD_TYPE (&mad, SUBN_ADM_GETTABLE);
	MAD_SET_VERSION_INFO(&mad, STL_BASE_VERSION, MCLASS_SUBN_ADM, STL_SA_CLASS_VERSION);
	MAD_SET_TRANSACTION_ID(&mad, trans_id++); //<<16???

	// Process the command.
	switch ((int)pQuery->OutputType) {
	case OutputTypeClassPortInfo:
		{
			IB_CLASS_PORT_INFO_RESULTS *pCPIR;
			IB_CLASS_PORT_INFO *pCPI;

			if (pQuery->InputType != InputTypeNoInput) {
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));

				fstatus = FINVALID_PARAMETER; goto done;
			}

			MAD_SET_VERSION_INFO(&mad, IB_BASE_VERSION, MCLASS_SUBN_ADM, 
								 IB_SUBN_ADM_CLASS_VERSION);
			MAD_SET_ATTRIB_ID(&mad, SA_ATTRIB_CLASS_PORT_INFO);
			MAD_SET_METHOD_TYPE(&mad, SUBN_ADM_GET);
			
			fstatus = sa_query_common(&mad, &pRsp, sizeof(IB_CLASS_PORT_INFO), &pQR, port);
			if (fstatus != FSUCCESS) break;

			pCPIR = (IB_CLASS_PORT_INFO_RESULTS*)pQR->QueryResult;
			pCPI = &pCPIR->ClassPortInfo[0];
			
			// There should only be one ClassPortInfo result.
			if (pCPIR->NumClassPortInfo > 0) {
				*pCPI = *((IB_CLASS_PORT_INFO*)(GET_RESULT_OFFSET(pRsp, 0)));
				BSWAP_IB_CLASS_PORT_INFO(pCPI);
			}
		}
		break;
	case OutputTypeStlClassPortInfo:
		{
			STL_CLASS_PORT_INFO_RESULT *pCPIR;
			STL_CLASS_PORT_INFO *pCPI;

			if (pQuery->InputType != InputTypeNoInput) {
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));

				fstatus = FINVALID_PARAMETER; goto done;
			}

			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_CLASS_PORT_INFO);
			MAD_SET_METHOD_TYPE(&mad, SUBN_ADM_GET);
			
			fstatus = sa_query_common(&mad, &pRsp, sizeof(STL_CLASS_PORT_INFO), &pQR, port);
			if (fstatus != FSUCCESS) break;

			pCPIR = (STL_CLASS_PORT_INFO_RESULT*)pQR->QueryResult;
			pCPI = &pCPIR->ClassPortInfo;
			
			// There should only be one ClassPortInfo result.
			if (pCPIR->NumClassPortInfo > 0) {
				*pCPI = *((STL_CLASS_PORT_INFO*)(GET_RESULT_OFFSET(pRsp, 0)));
				BSWAP_STL_CLASS_PORT_INFO(pCPI);
			}
		}
		break;
	case OutputTypeNodeRecord:       // Legacy, IB query
		{
			NODE_RECORD_RESULTS *pNRR;
			IB_NODE_RECORD      *pNR;

			MAD_SET_VERSION_INFO(&mad, IB_BASE_VERSION, MCLASS_SUBN_ADM, IB_SUBN_ADM_CLASS_VERSION);

			// Take care of input types in fillIn...
			if (fillInIbNodeRecord(&mad, pQuery) != FSUCCESS) break;

			fstatus = sa_query_common(&mad, &pRsp, sizeof (IB_NODE_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) break;

			// Translate the data.
			pNRR = (NODE_RECORD_RESULTS*)pQR->QueryResult;
			pNR = pNRR->NodeRecords;
			for (i=0; i< pNRR->NumNodeRecords; i++, pNR++) {
				*pNR =  * ((IB_NODE_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_IB_NODE_RECORD(pNR);
			}
		}
		break;

	/* Group All STL NodeInfo Record based OutputTypes */
	case OutputTypeStlNodeRecord:
	case OutputTypeStlSystemImageGuid:
	case OutputTypeStlNodeGuid:
	case OutputTypeStlPortGuid:
	case OutputTypeStlLid:
	case OutputTypeStlNodeDesc:
		{
			STL_NODE_RECORD *pNR;

			fstatus = fillInNodeRecord(&mad, pQuery);
			if (fstatus != FSUCCESS) break;

			fstatus = sa_query_common(&mad, &pRsp, sizeof(STL_NODE_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) break;

			// Translate the data.
			switch ((int)pQuery->OutputType) {
			case OutputTypeStlNodeRecord:
				{
					STL_NODE_RECORD_RESULTS *pNRR = (STL_NODE_RECORD_RESULTS *)pQR->QueryResult;
					pNR = pNRR->NodeRecords;
					for (i=0; i< pNRR->NumNodeRecords; i++, pNR++) {
						*pNR = *((STL_NODE_RECORD *)(GET_RESULT_OFFSET(pRsp, i)));
						BSWAP_STL_NODE_RECORD(pNR);
					}
				}
				break;
			case OutputTypeStlSystemImageGuid:
				{
					GUID_RESULTS *pGR = (GUID_RESULTS*)pQR->QueryResult;
					EUI64 *pGuid = pGR->Guids;
					for (i=0; i< pGR->NumGuids; i++, pGuid++) {
						pNR = ((STL_NODE_RECORD *)(GET_RESULT_OFFSET(pRsp, i)));
						*pGuid = ntoh64(pNR->NodeInfo.SystemImageGUID);
					}
				}
				break;
			case OutputTypeStlNodeGuid:
				{
					GUID_RESULTS *pGR = (GUID_RESULTS*)pQR->QueryResult;
					EUI64 *pGuid = pGR->Guids;
					for (i=0; i< pGR->NumGuids; i++, pGuid++) {
						pNR = ((STL_NODE_RECORD *)(GET_RESULT_OFFSET(pRsp, i)));
						*pGuid = ntoh64(pNR->NodeInfo.NodeGUID);
					}
				}
				break;
			case OutputTypeStlPortGuid:
				{
					GUID_RESULTS *pGR = (GUID_RESULTS*)pQR->QueryResult;
					EUI64 *pGuid = pGR->Guids;
					for (i=0; i< pGR->NumGuids; i++, pGuid++) {
						pNR = ((STL_NODE_RECORD *)(GET_RESULT_OFFSET(pRsp, i)));
						*pGuid = ntoh64(pNR->NodeInfo.PortGUID);
					}
				}
				break;
			case OutputTypeStlLid:
				{
					STL_LID_RESULTS *pLR = (STL_LID_RESULTS *)pQR->QueryResult;
					STL_LID *pLid = pLR->Lids;
					for (i=0; i< pLR->NumLids; i++, pLid++) {
						pNR = ((STL_NODE_RECORD *)(GET_RESULT_OFFSET(pRsp, i)));
						*pLid = ntoh32(pNR->RID.LID);
					}
				}
				break;
			case OutputTypeStlNodeDesc:
				{
					STL_NODEDESC_RESULTS *pNDR = (STL_NODEDESC_RESULTS *)pQR->QueryResult;
					STL_NODE_DESCRIPTION *pDesc = pNDR->NodeDescs;
					for (i=0; i< pNDR->NumDescs; i++, pDesc++) {
						pNR = ((STL_NODE_RECORD *)(GET_RESULT_OFFSET(pRsp, i)));
						*pDesc = pNR->NodeDesc;
					}
				}
				break;
			}
		}
		break;

	case OutputTypePortInfoRecord:
		{
			PORTINFO_RECORD_RESULTS *pPIR;
			IB_PORTINFO_RECORD      *pPI = (IB_PORTINFO_RECORD *)mad.Data;
			int						extended_data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:     
				break;
			case InputTypeLid:           
				mad.SaHdr.ComponentMask = IB_PORTINFO_RECORD_COMP_ENDPORTLID;
				pPI->RID.s.EndPortLID = pQuery->InputValue.IbPortInfoRecord.Lid;
				break;
			default:
				OMGT_OUTPUT_ERROR(port,"Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}

			BSWAP_IB_PORTINFO_RECORD(pPI, TRUE);
			MAD_SET_ATTRIB_ID(&mad, SA_ATTRIB_PORTINFO_RECORD);
			MAD_SET_VERSION_INFO(&mad, IB_BASE_VERSION, MCLASS_SUBN_ADM, 
								 IB_SUBN_ADM_CLASS_VERSION);

			fstatus = sa_query_common(&mad, &pRsp, sizeof (IB_PORTINFO_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) break;

			// Translate the data.
			pPIR = (PORTINFO_RECORD_RESULTS*)pQR->QueryResult;
			pPI  = pPIR->PortInfoRecords;
			extended_data = ( (pRsp->SaHdr.AttributeOffset * 8) >=
							  sizeof(IB_PORTINFO_RECORD) );

			for (i=0; i< pPIR->NumPortInfoRecords; i++, pPI++) {
				*pPI =  * ((IB_PORTINFO_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_IB_PORTINFO_RECORD(pPI, extended_data);
				// Clear IB_LINK_SPEED_10G if QDR is overloaded
				if (extended_data) {
					if ( pPI->PortInfoData.CapabilityMask.s.IsExtendedSpeedsSupported &&
						 !( pPI->RID.s.Options &
							IB_PORTINFO_RECORD_OPTIONS_QDRNOTOVERLOADED ) ) {
						if (pPI->PortInfoData.LinkSpeedExt.Active)
							pPI->PortInfoData.LinkSpeed.Active &= ~IB_LINK_SPEED_10G;
						if (pPI->PortInfoData.LinkSpeedExt.Supported)
							pPI->PortInfoData.Link.SpeedSupported &= ~IB_LINK_SPEED_10G;
						if (pPI->PortInfoData.LinkSpeedExt.Enabled)
							pPI->PortInfoData.LinkSpeed.Enabled &= ~IB_LINK_SPEED_10G;
					}
				}
				else {
					pPI->PortInfoData.LinkSpeedExt.Active = 0;
					pPI->PortInfoData.LinkSpeedExt.Supported = 0;
					pPI->PortInfoData.LinkSpeedExt.Enabled = 0;
				}
			}
		}
		break;

	case OutputTypeStlPortInfoRecord:
		{
			STL_PORTINFO_RECORD_RESULTS	*pPIR;
			STL_PORTINFO_RECORD			*pPI = (STL_PORTINFO_RECORD *)mad.Data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:     
				break;
			case InputTypeLid:           
				mad.SaHdr.ComponentMask = STL_PORTINFO_RECORD_COMP_ENDPORTLID;
				pPI->RID.EndPortLID = pQuery->InputValue.PortInfoRecord.Lid;
				break;
			default:
				OMGT_OUTPUT_ERROR(port,"Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}

			BSWAP_STL_PORTINFO_RECORD(pPI);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_PORTINFO_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof (STL_PORTINFO_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) break;

			// Translate the data.
			pPIR = (STL_PORTINFO_RECORD_RESULTS*)pQR->QueryResult;
			pPI  = pPIR->PortInfoRecords;

			for (i=0; i< pPIR->NumPortInfoRecords; i++, pPI++) {
				*pPI =  * ((STL_PORTINFO_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_STL_PORTINFO_RECORD(pPI);
			}
		}
		break;

	case OutputTypeStlLinkRecord:       
		{
			STL_LINK_RECORD_RESULTS *pLRR;
			STL_LINK_RECORD      *pLR = (STL_LINK_RECORD*)mad.Data;

			pLR->LinkCondition = 0;

			switch (pQuery->InputType) {
			case InputTypeNoInput:     
				break;
			case InputTypeLid:           
				mad.SaHdr.ComponentMask = IB_LINK_RECORD_COMP_FROMLID;
				pLR->RID.FromLID = pQuery->InputValue.LinkRecord.Lid;
				break;
			case InputTypeLinkCondition:
				mad.SaHdr.ComponentMask = STL_LINK_REC_LINK_CONDITION;
				pLR->LinkCondition = pQuery->InputValue.LinkRecord.LinkConditionMask;
				break;
			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}

			BSWAP_STL_LINK_RECORD(pLR);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_LINK_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof (STL_LINK_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) break;

			// Translate the data.
			pLRR = (STL_LINK_RECORD_RESULTS*)pQR->QueryResult;
			pLR = pLRR->LinkRecords;
			for (i=0; i< pLRR->NumLinkRecords; i++, pLR++) {
				*pLR =  * ((STL_LINK_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_STL_LINK_RECORD(pLR);
			}
		}
		break;
  
	case OutputTypeStlSwitchInfoRecord:
    	{
			STL_SWITCHINFO_RECORD_RESULTS *pSIR = 0;
			STL_SWITCHINFO_RECORD	      *pSI = (STL_SWITCHINFO_RECORD*)mad.Data;
   
			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = STL_SWITCHINFO_RECORD_COMP_LID;
				pSI->RID.LID = pQuery->InputValue.SwitchInfoRecord.Lid;
				break;
			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}

			pSI->Reserved = 0;

			BSWAP_STL_SWITCHINFO_RECORD(pSI);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_SWITCHINFO_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof(STL_SWITCHINFO_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) break;

			pSIR = (STL_SWITCHINFO_RECORD_RESULTS*)pQR->QueryResult;
			pSI = pSIR->SwitchInfoRecords;
 
			for (i = 0; i < pSIR->NumSwitchInfoRecords; ++i, ++pSI) {
				*pSI = *((STL_SWITCHINFO_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_STL_SWITCHINFO_RECORD(pSI);
			}
		}
		break;

	case OutputTypeStlSMInfoRecord:     
		{   
			STL_SMINFO_RECORD_RESULTS *pSMIR = 0;
			STL_SMINFO_RECORD      *pSMI = (STL_SMINFO_RECORD*)mad.Data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:     
				break;
			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}

			pSMI->Reserved = 0;
                           
			BSWAP_STL_SMINFO_RECORD(pSMI);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_SMINFO_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof (STL_SMINFO_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) break;

			// Translate the data.
			pSMIR = (STL_SMINFO_RECORD_RESULTS*)pQR->QueryResult;
			pSMI  = pSMIR->SMInfoRecords;
			for (i=0; i< pSMIR->NumSMInfoRecords; i++, pSMI++) {
				*pSMI =  * ((STL_SMINFO_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_STL_SMINFO_RECORD(pSMI);
			}
		}
		break;

	case OutputTypePathRecord:       
	case OutputTypePathRecordNetworkOrder:
		{   
			// Nota Bene: Path Records are different from other SA Queries
			// because there are two different queries that can result
			// in a list of Path Records. The first is an IB_PATH_RECORD
			// the second is an IB_MULTIPATH_RECORD.
			//
			// This slightly complicates the code in that the mad.Data
			// buffer may get cast as either record type, depending on 
			// the input arguments that were provided.
			
			PATH_RESULTS   *pPRR = 0;
			IB_PATH_RECORD *pPR = 0;
			IB_MULTIPATH_RECORD *pMPR = 0;
			uint16_t length = sizeof(IB_PATH_RECORD);
			int i;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				pPR = (IB_PATH_RECORD *)mad.Data;
				MAD_SET_ATTRIB_ID(&mad, SA_ATTRIB_PATH_RECORD);
				/* node record query??? */
				mad.SaHdr.ComponentMask = IB_PATH_RECORD_COMP_SGID |
					IB_PATH_RECORD_COMP_REVERSIBLE |
					IB_PATH_RECORD_COMP_NUMBPATH;
				pPR->SGID = pQuery->InputValue.IbPathRecord.SourceGid;
				pPR->Reversible                    = 1;
				pPR->NumbPath                      = PATHRECORD_NUMBPATH;
				BSWAP_IB_PATH_RECORD(pPR);
				break;


			case InputTypePKey:
				pPR = (IB_PATH_RECORD *)mad.Data;
				MAD_SET_ATTRIB_ID(&mad, SA_ATTRIB_PATH_RECORD);
				mad.SaHdr.ComponentMask = IB_PATH_RECORD_COMP_SGID |
					IB_PATH_RECORD_COMP_PKEY |
					IB_PATH_RECORD_COMP_REVERSIBLE |
					IB_PATH_RECORD_COMP_NUMBPATH;
				pPR->SGID = pQuery->InputValue.IbPathRecord.PKey.SourceGid;
				pPR->Reversible                    = 1;
				pPR->P_Key 		                   = pQuery->InputValue.IbPathRecord.PKey.PKey;
				pPR->NumbPath                      = PATHRECORD_NUMBPATH;
				BSWAP_IB_PATH_RECORD(pPR);
				break;

			case InputTypeSL:
				pPR = (IB_PATH_RECORD *)mad.Data;
				MAD_SET_ATTRIB_ID(&mad, SA_ATTRIB_PATH_RECORD);
				mad.SaHdr.ComponentMask = IB_PATH_RECORD_COMP_SGID |
					IB_PATH_RECORD_COMP_SL |
					IB_PATH_RECORD_COMP_REVERSIBLE |
					IB_PATH_RECORD_COMP_NUMBPATH;
				pPR->SGID = pQuery->InputValue.IbPathRecord.SL.SourceGid;
				pPR->Reversible                    = 1;
				pPR->u2.s.SL 	                   = pQuery->InputValue.IbPathRecord.SL.SL;
				pPR->NumbPath                      = PATHRECORD_NUMBPATH;
				BSWAP_IB_PATH_RECORD(pPR);
				break;

			case InputTypeServiceId:
				pPR = (IB_PATH_RECORD *)mad.Data;
				MAD_SET_ATTRIB_ID(&mad, SA_ATTRIB_PATH_RECORD);
				mad.SaHdr.ComponentMask = IB_PATH_RECORD_COMP_SGID |
					IB_PATH_RECORD_COMP_SERVICEID |
					IB_PATH_RECORD_COMP_REVERSIBLE |
					IB_PATH_RECORD_COMP_NUMBPATH;
				pPR->SGID = pQuery->InputValue.IbPathRecord.ServiceId.SourceGid;
				pPR->Reversible                    = 1;
				pPR->ServiceID	                   = pQuery->InputValue.IbPathRecord.ServiceId.ServiceId;
				pPR->NumbPath                      = PATHRECORD_NUMBPATH;
				BSWAP_IB_PATH_RECORD(pPR);
				break;

			case InputTypePortGuid:
			case InputTypePortGuidPair:
				pPR = (IB_PATH_RECORD *)mad.Data;
				MAD_SET_ATTRIB_ID(&mad, SA_ATTRIB_PATH_RECORD);
				mad.SaHdr.ComponentMask = IB_PATH_RECORD_COMP_DGID |
					IB_PATH_RECORD_COMP_SGID |
					IB_PATH_RECORD_COMP_REVERSIBLE |
					IB_PATH_RECORD_COMP_NUMBPATH;
				pPR->SGID.Type.Global.SubnetPrefix = pQuery->InputValue.IbPathRecord.PortGuid.SharedSubnetPrefix;
				pPR->DGID.Type.Global.SubnetPrefix = pQuery->InputValue.IbPathRecord.PortGuid.SharedSubnetPrefix;
				pPR->SGID.Type.Global.InterfaceID  = pQuery->InputValue.IbPathRecord.PortGuid.SourcePortGuid;
				pPR->DGID.Type.Global.InterfaceID  = pQuery->InputValue.IbPathRecord.PortGuid.DestPortGuid;
				pPR->Reversible                    = 1;
				pPR->NumbPath                      = PATHRECORD_NUMBPATH;
				BSWAP_IB_PATH_RECORD(pPR);
				break;

			case InputTypePortGid:
			case InputTypeGidPair:
				pPR = (IB_PATH_RECORD *)mad.Data;
				MAD_SET_ATTRIB_ID(&mad, SA_ATTRIB_PATH_RECORD);
				mad.SaHdr.ComponentMask = IB_PATH_RECORD_COMP_DGID |
					IB_PATH_RECORD_COMP_SGID |
					IB_PATH_RECORD_COMP_REVERSIBLE |
					IB_PATH_RECORD_COMP_NUMBPATH; 
				pPR->DGID = pQuery->InputValue.IbPathRecord.PortGid.DestGid;
				pPR->SGID = pQuery->InputValue.IbPathRecord.PortGid.SourceGid;
				pPR->Reversible = 1;
				pPR->NumbPath = PATHRECORD_NUMBPATH;
				BSWAP_IB_PATH_RECORD(pPR);
				break;
			case InputTypeLid:
				pPR = (IB_PATH_RECORD *)mad.Data;
				MAD_SET_ATTRIB_ID(&mad, SA_ATTRIB_PATH_RECORD);
				// This is going to be tricky.
				// I need to specify a source and destination for a path to be valid.
				// In this case - I have a dest lid, but my src lid is unknown to me.
				// BUT - I have my port lid and can create my port GID.
				// So - I'll use a gid for the source and a lid for dest....
				mad.SaHdr.ComponentMask = IB_PATH_RECORD_COMP_DLID |
					IB_PATH_RECORD_COMP_SGID |
					IB_PATH_RECORD_COMP_REVERSIBLE |
					IB_PATH_RECORD_COMP_NUMBPATH;
				pPR->SGID = pQuery->InputValue.IbPathRecord.Lid.SourceGid;
				pPR->DLID = pQuery->InputValue.IbPathRecord.Lid.DLid;
				pPR->Reversible                    = 1;
				pPR->NumbPath                      = PATHRECORD_NUMBPATH;
				BSWAP_IB_PATH_RECORD(pPR);
				break;

			case InputTypePathRecord:
			case InputTypePathRecordNetworkOrder:
				pPR = (IB_PATH_RECORD *)mad.Data;
				MAD_SET_ATTRIB_ID(&mad, SA_ATTRIB_PATH_RECORD);
				mad.SaHdr.ComponentMask = pQuery->InputValue.IbPathRecord.PathRecord.ComponentMask;
				*pPR = pQuery->InputValue.IbPathRecord.PathRecord.PathRecord;

				if (pQuery->InputType == InputTypePathRecord) {
					BSWAP_IB_PATH_RECORD(pPR);
				}
				break;

			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}

			if(pPR){
				pPR->u2.s.Reserved2 = 0;
				memset(pPR->Reserved2, 0, sizeof(pPR->Reserved2));
			}
			if(pMPR){
				pMPR->u2.s.Reserved2 = 0;
				pMPR->Reserved4= 0;
			}

			MAD_SET_VERSION_INFO(&mad, 
								 IB_BASE_VERSION, 
								 MCLASS_SUBN_ADM, 
								 IB_SUBN_ADM_CLASS_VERSION);

			fstatus = sa_query_common(&mad, &pRsp, length, &pQR, port);
			if (fstatus != FSUCCESS) break;

			// Translate the data.
			pPRR = (PATH_RESULTS*)pQR->QueryResult;
			pPR  = pPRR->PathRecords;
			for (i=0; i< pPRR->NumPathRecords; i++, pPR++) {
				*pPR =  * ((IB_PATH_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				/* We do not want to swap the OutputTypePathRecordNetworkOrder type */
				if (pQuery->OutputType == OutputTypePathRecord) {
					BSWAP_IB_PATH_RECORD(pPR);
				}
			}
		}           
		break;

	case OutputTypeStlTraceRecord:   
        {   
			IB_PATH_RECORD				*pPR = (IB_PATH_RECORD*)mad.Data;
			STL_TRACE_RECORD_RESULTS 	*pTRR;
			STL_TRACE_RECORD			*pTR;

			switch (pQuery->InputType) {
			case InputTypePathRecord:
				mad.SaHdr.ComponentMask = pQuery->InputValue.TraceRecord.PathRecord.ComponentMask;
				*pPR = pQuery->InputValue.TraceRecord.PathRecord.PathRecord;
				break;
			case InputTypePortGuid:
			case InputTypePortGuidPair:
				mad.SaHdr.ComponentMask = IB_PATH_RECORD_COMP_DGID |
					IB_PATH_RECORD_COMP_SGID |
					IB_PATH_RECORD_COMP_REVERSIBLE |
					IB_PATH_RECORD_COMP_NUMBPATH;
				pPR->SGID.Type.Global.SubnetPrefix = pQuery->InputValue.TraceRecord.PortGuid.SharedSubnetPrefix;
				pPR->DGID.Type.Global.SubnetPrefix = pQuery->InputValue.TraceRecord.PortGuid.SharedSubnetPrefix;
				pPR->SGID.Type.Global.InterfaceID  = pQuery->InputValue.TraceRecord.PortGuid.SourcePortGuid;
				pPR->DGID.Type.Global.InterfaceID  = pQuery->InputValue.TraceRecord.PortGuid.DestPortGuid;
				pPR->Reversible                    = 1;
				pPR->NumbPath                      = PATHRECORD_NUMBPATH;
				break;
			case InputTypeGidPair:
			case InputTypePortGid:
				mad.SaHdr.ComponentMask = IB_PATH_RECORD_COMP_DGID |
					IB_PATH_RECORD_COMP_SGID |
					IB_PATH_RECORD_COMP_REVERSIBLE |
					IB_PATH_RECORD_COMP_NUMBPATH;
				pPR->SGID = pQuery->InputValue.TraceRecord.PortGid.SourceGid;
				pPR->DGID = pQuery->InputValue.TraceRecord.PortGid.DestGid;
				pPR->Reversible                    = 1;
				pPR->NumbPath                      = PATHRECORD_NUMBPATH;
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = IB_PATH_RECORD_COMP_DLID |
					IB_PATH_RECORD_COMP_SLID |
					IB_PATH_RECORD_COMP_REVERSIBLE |
					IB_PATH_RECORD_COMP_NUMBPATH;
				(void)omgt_port_get_port_lid(port, (uint32_t *)&pPR->SLID);
				pPR->DLID                          = pQuery->InputValue.TraceRecord.Lid.DLid;
				pPR->Reversible                    = 1;
				pPR->NumbPath                      = PATHRECORD_NUMBPATH;
				break;

			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}
                           
			BSWAP_IB_PATH_RECORD(pPR);
			MAD_SET_METHOD_TYPE (&mad, SUBN_ADM_GETTRACETABLE);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_TRACE_RECORD);
			
			fstatus = sa_query_common(&mad, &pRsp, sizeof(IB_PATH_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) break;

			// Translate the data.
			pTRR = (STL_TRACE_RECORD_RESULTS*)pQR->QueryResult;
			pTR  = pTRR->TraceRecords;
			for (i=0; i< pTRR->NumTraceRecords; i++, pTR++) {
				*pTR =  * ((STL_TRACE_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				pTR->Reserved = 0;
				pTR->Reserved2 = 0;
				BSWAP_STL_TRACE_RECORD(pTR);
				pTR->NodeID ^= STL_TRACE_RECORD_COMP_ENCRYPT_MASK;
				pTR->ChassisID ^= STL_TRACE_RECORD_COMP_ENCRYPT_MASK;
				pTR->EntryPortID ^= STL_TRACE_RECORD_COMP_ENCRYPT_MASK;
				pTR->ExitPortID ^= STL_TRACE_RECORD_COMP_ENCRYPT_MASK;
			}
		}           
		break;

	case OutputTypeServiceRecord:   
		{   
			SERVICE_RECORD_RESULTS *pSRR;
			IB_SERVICE_RECORD      *pSR = (IB_SERVICE_RECORD*)mad.Data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypePortGid:
				mad.SaHdr.ComponentMask = IB_SERVICE_RECORD_COMP_SERVICEGID;
				pSR->RID.ServiceGID = pQuery->InputValue.IbServiceRecord.ServiceGid;
				break;
			case InputTypeServiceId:
				mad.SaHdr.ComponentMask = IB_SERVICE_RECORD_COMP_SERVICEID;
				pSR->RID.ServiceID = pQuery->InputValue.IbServiceRecord.ServiceId;
				break;
			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}
                           
			BSWAP_IB_SERVICE_RECORD(pSR);
			MAD_SET_ATTRIB_ID(&mad, SA_ATTRIB_SERVICE_RECORD);
			MAD_SET_VERSION_INFO(&mad, IB_BASE_VERSION, MCLASS_SUBN_ADM, 
								 IB_SUBN_ADM_CLASS_VERSION);

			fstatus = sa_query_common(&mad, &pRsp, sizeof (IB_SERVICE_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) break;

			// Translate the data.
			pSRR = (SERVICE_RECORD_RESULTS*)pQR->QueryResult;
			pSR  = pSRR->ServiceRecords;
			for (i=0; i< pSRR->NumServiceRecords; i++, pSR++) {
				*pSR =  * ((IB_SERVICE_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_IB_SERVICE_RECORD(pSR);
			}
		}
		break;


	case OutputTypeMcMemberRecord:
		{
			MCMEMBER_RECORD_RESULTS *pIbMCRR;
			IB_MCMEMBER_RECORD	    *pIbMCR = (IB_MCMEMBER_RECORD*)mad.Data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypePortGid:
				mad.SaHdr.ComponentMask = IB_MCMEMBER_RECORD_COMP_PORTGID;
				pIbMCR->RID.PortGID = pQuery->InputValue.IbMcMemberRecord.PortGid;
				break;           
			case InputTypeMcGid:
				mad.SaHdr.ComponentMask = IB_MCMEMBER_RECORD_COMP_MGID;
				pIbMCR->RID.MGID = pQuery->InputValue.IbMcMemberRecord.McGid;
				break;           
			case InputTypeLid:
				mad.SaHdr.ComponentMask = IB_MCMEMBER_RECORD_COMP_MLID;
				pIbMCR->MLID = MCAST32_TO_MCAST16(pQuery->InputValue.IbMcMemberRecord.Lid);
				break;
			case InputTypePKey:
				mad.SaHdr.ComponentMask = IB_MCMEMBER_RECORD_COMP_PKEY;
				pIbMCR->P_Key = pQuery->InputValue.IbMcMemberRecord.PKey;
				break;
                        case InputTypeSL:
                                mad.SaHdr.ComponentMask = IB_MCMEMBER_RECORD_COMP_SL;
                                pIbMCR->u1.s.SL = pQuery->InputValue.IbMcMemberRecord.SL;
                                break;
			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}

			BSWAP_IB_MCMEMBER_RECORD(pIbMCR);
			MAD_SET_ATTRIB_ID(&mad, SA_ATTRIB_MCMEMBER_RECORD);

			MAD_SET_VERSION_INFO(&mad, IB_BASE_VERSION, MCLASS_SUBN_ADM,
								 IB_SUBN_ADM_CLASS_VERSION);

			fstatus = sa_query_common(&mad, &pRsp, sizeof (IB_MCMEMBER_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) break;

			// Translate the data.
			pIbMCRR = (MCMEMBER_RECORD_RESULTS*)pQR->QueryResult;
			pIbMCR  = pIbMCRR->McMemberRecords;
			for (i=0; i< pIbMCRR->NumMcMemberRecords; i++, pIbMCR++) {
				*pIbMCR =  * ((IB_MCMEMBER_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_IB_MCMEMBER_RECORD(pIbMCR);
			}
		}
		break;

	case OutputTypeInformInfoRecord:
		{   
			INFORM_INFO_RECORD_RESULTS *pIIRR;
			IB_INFORM_INFO_RECORD      *pIIR = (IB_INFORM_INFO_RECORD*)mad.Data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypePortGid:
				mad.SaHdr.ComponentMask = IB_INFORMINFO_RECORD_COMP_SUBSCRIBERGID;
				pIIR->RID.SubscriberGID = pQuery->InputValue.IbInformInfoRecord.SubscriberGID;
				break;
			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}

			BSWAP_IB_INFORM_INFO_RECORD(pIIR);
			MAD_SET_ATTRIB_ID(&mad, SA_ATTRIB_INFORM_INFO_RECORD);
			MAD_SET_VERSION_INFO(&mad, IB_BASE_VERSION, MCLASS_SUBN_ADM,
								 IB_SUBN_ADM_CLASS_VERSION);

			fstatus = sa_query_common(&mad, &pRsp, sizeof (IB_INFORM_INFO_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) break;

			// Translate the data.
			pIIRR = (INFORM_INFO_RECORD_RESULTS*)pQR->QueryResult;
			pIIR  = pIIRR->InformInfoRecords;
			for (i=0; i< pIIRR->NumInformInfoRecords; i++, pIIR++) {
				*pIIR =  * ((IB_INFORM_INFO_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_IB_INFORM_INFO_RECORD(pIIR);
			}
		}
		break;

	case OutputTypeStlInformInfoRecord:
		{   
			STL_INFORM_INFO_RECORD_RESULTS *pIIRR;
			STL_INFORM_INFO_RECORD      *pIIR = (STL_INFORM_INFO_RECORD*)mad.Data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = STL_INFORM_INFO_REC_COMP_SUBSCRIBER_LID;
				pIIR->RID.SubscriberLID = pQuery->InputValue.StlInformInfoRecord.SubscriberLID;
				break;
			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}

			pIIR->Reserved = 0;

			BSWAP_STL_INFORM_INFO_RECORD(pIIR);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_INFORM_INFO_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof (STL_INFORM_INFO_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) break;

			// Translate the data.
			pIIRR = (STL_INFORM_INFO_RECORD_RESULTS*)pQR->QueryResult;
			pIIR  = pIIRR->InformInfoRecords;
			for (i=0; i< pIIRR->NumInformInfoRecords; i++, pIIR++) {
				*pIIR =  * ((STL_INFORM_INFO_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_STL_INFORM_INFO_RECORD(pIIR);
			}
		}
		break;
	case OutputTypeStlSCSCTableRecord:
		{
			STL_SC_MAPPING_TABLE_RECORD_RESULTS *pSCSCRR;
			STL_SC_MAPPING_TABLE_RECORD		*pSCSCR = (STL_SC_MAPPING_TABLE_RECORD*)mad.Data;

			pSCSCR->Reserved = 0;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = STL_SC2SC_RECORD_COMP_LID;
				pSCSCR->RID.LID = pQuery->InputValue.ScScTableRecord.Lid;
				break;
			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}

			BSWAP_STL_SC_MAPPING_TABLE_RECORD(pSCSCR);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_SC_MAPTBL_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof(STL_SC_MAPPING_TABLE_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) break;

			pSCSCRR = (STL_SC_MAPPING_TABLE_RECORD_RESULTS*)pQR->QueryResult;
			pSCSCR  = pSCSCRR->SCSCRecords;
			for (i=0; i < pSCSCRR->NumSCSCTableRecords; i++, pSCSCR++) {
				*pSCSCR = *((STL_SC_MAPPING_TABLE_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_STL_SC_MAPPING_TABLE_RECORD(pSCSCR);
			}
		}
		break;

	case OutputTypeStlSLSCTableRecord:
		{	
			STL_SL2SC_MAPPING_TABLE_RECORD_RESULTS *pSLSCRR;
			STL_SL2SC_MAPPING_TABLE_RECORD *pSLSCR = (STL_SL2SC_MAPPING_TABLE_RECORD*)mad.Data;

			pSLSCR->RID.Reserved = 0;
			pSLSCR->Reserved2 = 0;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = STL_SL2SC_RECORD_COMP_LID; 
				pSLSCR->RID.LID = pQuery->InputValue.SlScTableRecord.Lid;
				break;
			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER;
				goto done;
			}
			BSWAP_STL_SL2SC_MAPPING_TABLE_RECORD(pSLSCR);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_SL2SC_MAPTBL_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof(STL_SL2SC_MAPPING_TABLE_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) {
				break;
			}

			pSLSCRR = (STL_SL2SC_MAPPING_TABLE_RECORD_RESULTS*)pQR->QueryResult;
			pSLSCR = pSLSCRR->SLSCRecords;
			for (i=0; i < pSLSCRR->NumSLSCTableRecords; i++, pSLSCR++) {
				*pSLSCR = *((STL_SL2SC_MAPPING_TABLE_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_STL_SL2SC_MAPPING_TABLE_RECORD(pSLSCR);
			}
		}
		break;

	case OutputTypeStlSCSLTableRecord:
		{	
			STL_SC2SL_MAPPING_TABLE_RECORD_RESULTS *pSCSLRR;
			STL_SC2SL_MAPPING_TABLE_RECORD *pSCSLR = (STL_SC2SL_MAPPING_TABLE_RECORD*)mad.Data;

			pSCSLR->RID.Reserved = 0;
			pSCSLR->Reserved2 = 0;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = STL_SC2SL_RECORD_COMP_LID; 
				pSCSLR->RID.LID = pQuery->InputValue.ScSlTableRecord.Lid;
				break;
			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER;
				goto done;
			}
			BSWAP_STL_SC2SL_MAPPING_TABLE_RECORD(pSCSLR);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_SC2SL_MAPTBL_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof(STL_SC2SL_MAPPING_TABLE_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) {
				break;
			}

			pSCSLRR = (STL_SC2SL_MAPPING_TABLE_RECORD_RESULTS*)pQR->QueryResult;
			pSCSLR = pSCSLRR->SCSLRecords;
			for (i=0; i < pSCSLRR->NumSCSLTableRecords; i++, pSCSLR++) {
				*pSCSLR = *((STL_SC2SL_MAPPING_TABLE_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_STL_SC2SL_MAPPING_TABLE_RECORD(pSCSLR);
			}
		}
		break;
	case OutputTypeStlSCVLtTableRecord:
		{
			STL_SC2PVL_T_MAPPING_TABLE_RECORD_RESULTS *pSCVLtRR;
			STL_SC2PVL_T_MAPPING_TABLE_RECORD *pSCVLtR = (STL_SC2PVL_T_MAPPING_TABLE_RECORD*)mad.Data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = STL_SC2VL_R_RECORD_COMP_LID;
				pSCVLtR->RID.LID = pQuery->InputValue.ScVlxTableRecord.Lid;
				break;
			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER;
				goto done;
			}
			BSWAP_STL_SC2VL_R_MAPPING_TABLE_RECORD(pSCVLtR);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_SC2VL_T_MAPTBL_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof(STL_SC2PVL_T_MAPPING_TABLE_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) {
				break;
			}

			pSCVLtRR = (STL_SC2PVL_T_MAPPING_TABLE_RECORD_RESULTS*)pQR->QueryResult;
			pSCVLtR = pSCVLtRR->SCVLtRecords;
			for (i=0; i < pSCVLtRR->NumSCVLtTableRecords; i++, pSCVLtR++) {
				*pSCVLtR = *((STL_SC2PVL_T_MAPPING_TABLE_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_STL_SC2VL_R_MAPPING_TABLE_RECORD(pSCVLtR);
			}
		}
		break;
	case OutputTypeStlSCVLntTableRecord:
		{
			STL_SC2PVL_NT_MAPPING_TABLE_RECORD_RESULTS *pSCVLntRR;
			STL_SC2PVL_NT_MAPPING_TABLE_RECORD *pSCVLntR = (STL_SC2PVL_NT_MAPPING_TABLE_RECORD*)mad.Data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = STL_SC2VL_R_RECORD_COMP_LID;
				pSCVLntR->RID.LID = pQuery->InputValue.ScVlxTableRecord.Lid;
				break;
			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER;
				goto done;
			}
			BSWAP_STL_SC2VL_R_MAPPING_TABLE_RECORD(pSCVLntR);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_SC2VL_NT_MAPTBL_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof(STL_SC2PVL_NT_MAPPING_TABLE_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) {
				break;
			}

			pSCVLntRR = (STL_SC2PVL_NT_MAPPING_TABLE_RECORD_RESULTS*)pQR->QueryResult;
			pSCVLntR = pSCVLntRR->SCVLntRecords;
			for (i=0; i < pSCVLntRR->NumSCVLntTableRecords; i++, pSCVLntR++) {
				*pSCVLntR = *((STL_SC2PVL_NT_MAPPING_TABLE_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_STL_SC2VL_R_MAPPING_TABLE_RECORD(pSCVLntR);
			}
		}
		break;
	case OutputTypeStlSCVLrTableRecord:
		{
			STL_SC2PVL_R_MAPPING_TABLE_RECORD_RESULTS *pSCVLrRR;
			STL_SC2PVL_R_MAPPING_TABLE_RECORD *pSCVLrR = (STL_SC2PVL_R_MAPPING_TABLE_RECORD*)mad.Data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = STL_SC2VL_R_RECORD_COMP_LID;
				pSCVLrR->RID.LID = pQuery->InputValue.ScVlxTableRecord.Lid;
				break;
			default:
				fprintf(stderr, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER;
				goto done;
			}
			BSWAP_STL_SC2VL_R_MAPPING_TABLE_RECORD(pSCVLrR);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_SC2VL_R_MAPTBL_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof(STL_SC2PVL_R_MAPPING_TABLE_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) {
				break;
			}

			pSCVLrRR = (STL_SC2PVL_R_MAPPING_TABLE_RECORD_RESULTS*)pQR->QueryResult;
			pSCVLrR = pSCVLrRR->SCVLrRecords;
			for (i=0; i < pSCVLrRR->NumSCVLrTableRecords; i++, pSCVLrR++) {
				*pSCVLrR = *((STL_SC2PVL_R_MAPPING_TABLE_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_STL_SC2VL_R_MAPPING_TABLE_RECORD(pSCVLrR);
			}
		}
		break;
	case OutputTypeStlSitSCVLtTableRecord:
		{
			STL_SIT_SC2VLT_MAPPING_TABLE_RECORD_RESULTS *pSitSCVLtRR;
			STL_SIT_SC2VLT_MAPPING_TABLE_RECORD *pSitSCVLtR = (STL_SIT_SC2VLT_MAPPING_TABLE_RECORD*)mad.Data;

			memset(pSitSCVLtR->Reserved, 0, sizeof(pSitSCVLtR->Reserved));

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = STL_SIT_SC2VLT_RECORD_COMP_LID;
				pSitSCVLtR->RID.LID = pQuery->InputValue.SitScVltTableRecord.Lid;
				break;
			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER;
				goto done;
			}

			BSWAP_STL_SIT_SC2VLT_MAPPING_TABLE_RECORD(pSitSCVLtR);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_SIT2SC2VL_T_MAPTBL_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof(STL_SIT_SC2VLT_MAPPING_TABLE_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) {
				break;
			}

			pSitSCVLtRR = (STL_SIT_SC2VLT_MAPPING_TABLE_RECORD_RESULTS*)pQR->QueryResult;
			pSitSCVLtR = pSitSCVLtRR->SitSCVLtRecords;
			for (i=0; i < pSitSCVLtRR->NumSitSCVLtTableRecords; i++, pSitSCVLtR++) {
				*pSitSCVLtR = *((STL_SIT_SC2VLT_MAPPING_TABLE_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_STL_SIT_SC2VLT_MAPPING_TABLE_RECORD(pSitSCVLtR);
			}
		}
		break;
	case OutputTypeStlVirtualizationInfoRecord:
		{
			STL_VIRTUALIZATION_INFO_RECORD_RESULTS *pVirtInfoRR;
			STL_VIRTUALIZATION_INFO_RECORD *pVirtInfoR = (STL_VIRTUALIZATION_INFO_RECORD *)mad.Data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = STL_VIRT_INFO_RECORD_COMP_LID;
				pVirtInfoR->RID.LID = pQuery->InputValue.VirtInfoRecord.Lid;
				break;
			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER;
				goto done;
			}

			BSWAPCOPY_STL_VIRTUALIZATION_INFO_RECORD(pVirtInfoR, pVirtInfoR);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_VIRT_INFO_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof(STL_VIRTUALIZATION_INFO_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) {
				break;
			}

			pVirtInfoRR = (STL_VIRTUALIZATION_INFO_RECORD_RESULTS *)pQR->QueryResult;
			pVirtInfoR = pVirtInfoRR->VirtualizationInfoRecords;
			for (i = 0; i < pVirtInfoRR->NumVirtualizationInfoRecords; i++, pVirtInfoR++) {
				*pVirtInfoR = *((STL_VIRTUALIZATION_INFO_RECORD *)GET_RESULT_OFFSET(pRsp, i));
				BSWAPCOPY_STL_VIRTUALIZATION_INFO_RECORD(pVirtInfoR, pVirtInfoR);
			}
		}
		break;
	case OutputTypeStlVNodeRecord:
		{
			STL_VNODE_RECORD_RESULTS *pVNodeRR;
			STL_VNODE_RECORD *pVNodeR = (STL_VNODE_RECORD *)mad.Data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				/* Filter by RID.VPortLID (the VPort's own LID, which for
				 * VPort0 mirrors the physical LID but for other VPorts is
				 * a distinct dedicated LID) -- there is no raw physical
				 * LID field in this record's RID. */
				mad.SaHdr.ComponentMask = STL_VNODE_RECORD_COMP_VPORTLID;
				pVNodeR->RID.VPortLID = pQuery->InputValue.VNodeRecord.Lid;
				break;
			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER;
				goto done;
			}

			BSWAPCOPY_STL_VNODE_RECORD(pVNodeR, pVNodeR);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_VNODE_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof(STL_VNODE_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) {
				break;
			}

			pVNodeRR = (STL_VNODE_RECORD_RESULTS *)pQR->QueryResult;
			pVNodeR = pVNodeRR->VNodeRecords;
			for (i = 0; i < pVNodeRR->NumVNodeRecords; i++, pVNodeR++) {
				*pVNodeR = *((STL_VNODE_RECORD *)GET_RESULT_OFFSET(pRsp, i));
				BSWAPCOPY_STL_VNODE_RECORD(pVNodeR, pVNodeR);
			}
		}
		break;
	case OutputTypeStlVPortInfoRecord:
		{
			STL_VPORT_INFO_RECORD_RESULTS *pVPortInfoRR;
			STL_VPORT_INFO_RECORD *pVPortInfoR = (STL_VPORT_INFO_RECORD *)mad.Data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = STL_VPORT_INFO_RECORD_COMP_VPORTLID;
				pVPortInfoR->RID.VPortLID = pQuery->InputValue.VPortInfoRecord.Lid;
				break;
			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER;
				goto done;
			}

			BSWAPCOPY_STL_VPORT_INFO_RECORD(pVPortInfoR, pVPortInfoR);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_VPORT_INFO_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof(STL_VPORT_INFO_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) {
				break;
			}

			pVPortInfoRR = (STL_VPORT_INFO_RECORD_RESULTS *)pQR->QueryResult;
			pVPortInfoR = pVPortInfoRR->VPortInfoRecords;
			for (i = 0; i < pVPortInfoRR->NumVPortInfoRecords; i++, pVPortInfoR++) {
				*pVPortInfoR = *((STL_VPORT_INFO_RECORD *)GET_RESULT_OFFSET(pRsp, i));
				BSWAPCOPY_STL_VPORT_INFO_RECORD(pVPortInfoR, pVPortInfoR);
			}
		}
		break;
	case OutputTypeStlVLid:
		{
			/* List the LIDs assigned to VPorts by issuing a VPortInfoRecord
			 * GetTable and returning RID.VPortLID of each record. VPort0 is
			 * skipped (it mirrors the physical port LID, which -o lid
			 * reports), as are unassigned (0) and duplicate LIDs.
			 *
			 * With an input LID, the LID may be either a VPort LID or the
			 * LID of a physical port.  The SA can only filter on VPortLID,
			 * which for a physical LID matches just VPort0 (never listed),
			 * so the query is sent unfiltered and the filter is applied here:
			 * a record is kept if its VPortLID is the requested LID, or if it
			 * is a VPort of the physical port whose VPort0 has that LID.
			 * Same record ordering contract as the SA VNodeRecord/
			 * VPortInfoRecord handlers: a physical port's records are
			 * contiguous and start with VPortIndex 0. */
			STL_LID_RESULTS *pLR;
			STL_VPORT_INFO_RECORD *pVPortInfoR = (STL_VPORT_INFO_RECORD *)mad.Data;
			uint32_t numRecs, numLids = 0, j;
			boolean filterByLid = FALSE;
			boolean inGroup = FALSE;
			STL_LID filterLid = STL_LID_RESERVED;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				/* No ComponentMask: filtered client-side, see above. */
				filterByLid = TRUE;
				filterLid = pQuery->InputValue.VPortInfoRecord.Lid;
				break;
			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER;
				goto done;
			}

			BSWAPCOPY_STL_VPORT_INFO_RECORD(pVPortInfoR, pVPortInfoR);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_VPORT_INFO_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof(STL_VPORT_INFO_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) {
				break;
			}

			/* sa_query_common sized the result for one VPortInfoRecord per
			 * response record, which is always large enough for one LID each. */
			pLR = (STL_LID_RESULTS *)pQR->QueryResult;
			numRecs = pLR->NumLids;
			for (i = 0; i < numRecs; i++) {
				STL_VPORT_INFO_RECORD vpr;
				boolean dup = FALSE;

				vpr = *((STL_VPORT_INFO_RECORD *)GET_RESULT_OFFSET(pRsp, i));
				BSWAPCOPY_STL_VPORT_INFO_RECORD(&vpr, &vpr);
				if (vpr.RID.VPortIndex == 0) {
					/* VPort0 starts a physical port's group; remember whether
					 * the requested LID is that physical port's LID. */
					inGroup = filterByLid && vpr.RID.VPortLID == filterLid;
					continue;
				}
				if (vpr.RID.VPortLID == STL_LID_RESERVED)
					continue;
				if (filterByLid && !inGroup && vpr.RID.VPortLID != filterLid)
					continue;
				for (j = 0; j < numLids; j++) {
					if (pLR->Lids[j] == vpr.RID.VPortLID) {
						dup = TRUE;
						break;
					}
				}
				if (!dup)
					pLR->Lids[numLids++] = vpr.RID.VPortLID;
			}
			pLR->NumLids = numLids;
			pQR->ResultDataSize = numLids * sizeof(STL_LID);
		}
		break;
	case OutputTypeStlVPortGUIDInfoRecord:
		{
			STL_VPORT_GUID_INFO_RECORD_RESULTS *pVPortGuidInfoRR;
			STL_VPORT_GUID_INFO_RECORD *pVPortGuidInfoR = (STL_VPORT_GUID_INFO_RECORD *)mad.Data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = STL_VPORT_GUID_INFO_RECORD_COMP_VPORTLID;
				pVPortGuidInfoR->RID.VPortLID = pQuery->InputValue.VPortGUIDInfoRecord.Lid;
				break;
			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER;
				goto done;
			}

			BSWAPCOPY_STL_VPORT_GUID_INFO_RECORD(pVPortGuidInfoR, pVPortGuidInfoR);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_VPORT_GUID_INFO_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof(STL_VPORT_GUID_INFO_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) {
				break;
			}

			pVPortGuidInfoRR = (STL_VPORT_GUID_INFO_RECORD_RESULTS *)pQR->QueryResult;
			pVPortGuidInfoR = pVPortGuidInfoRR->VPortGUIDInfoRecords;
			for (i = 0; i < pVPortGuidInfoRR->NumVPortGUIDInfoRecords; i++, pVPortGuidInfoR++) {
				*pVPortGuidInfoR = *((STL_VPORT_GUID_INFO_RECORD *)GET_RESULT_OFFSET(pRsp, i));
				BSWAPCOPY_STL_VPORT_GUID_INFO_RECORD(pVPortGuidInfoR, pVPortGuidInfoR);
			}
		}
		break;
	case OutputTypeStlVPortPartitionTableRecord:
		{
			STL_VPORT_PARTITION_TABLE_RECORD_RESULTS *pVPortPKeyRR;
			STL_VPORT_PARTITION_TABLE_RECORD *pVPortPKeyR = (STL_VPORT_PARTITION_TABLE_RECORD *)mad.Data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = STL_VPORT_PARTITION_TABLE_RECORD_COMP_VPORTLID;
				pVPortPKeyR->RID.VPortLID = pQuery->InputValue.VPortPartitionTableRecord.Lid;
				break;
			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER;
				goto done;
			}

			BSWAPCOPY_STL_VPORT_PARTITION_TABLE_RECORD(pVPortPKeyR, pVPortPKeyR);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_VPORT_PARTITION_TABLE_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof(STL_VPORT_PARTITION_TABLE_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) {
				break;
			}

			pVPortPKeyRR = (STL_VPORT_PARTITION_TABLE_RECORD_RESULTS *)pQR->QueryResult;
			pVPortPKeyR = pVPortPKeyRR->VPortPartitionTableRecords;
			for (i = 0; i < pVPortPKeyRR->NumVPortPartitionTableRecords; i++, pVPortPKeyR++) {
				*pVPortPKeyR = *((STL_VPORT_PARTITION_TABLE_RECORD *)GET_RESULT_OFFSET(pRsp, i));
				BSWAPCOPY_STL_VPORT_PARTITION_TABLE_RECORD(pVPortPKeyR, pVPortPKeyR);
			}
		}
		break;

	case OutputTypeStlVLArbTableRecord: 
		{
			STL_VLARBTABLE_RECORD_RESULTS  *pVLRR;
			STL_VLARBTABLE_RECORD       *pVLR = (STL_VLARBTABLE_RECORD*)mad.Data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = STL_VLARB_COMPONENTMASK_LID;
				pVLR->RID.LID = pQuery->InputValue.VlArbTableRecord.Lid;
				break;
			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}

			pVLR->Reserved = 0;

			BSWAP_STL_VLARBTABLE_RECORD(pVLR);

			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_VLARBTABLE_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof (STL_VLARBTABLE_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) break;

			// Translate the data.
			pVLRR = (STL_VLARBTABLE_RECORD_RESULTS*)pQR->QueryResult;
			pVLR  = pVLRR->VLArbTableRecords;
			for (i=0; i< pVLRR->NumVLArbTableRecords; i++, pVLR++) {
				*pVLR =  * ((STL_VLARBTABLE_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_STL_VLARBTABLE_RECORD(pVLR);
			}
		}
		break;

	case OutputTypeStlBwArbTableRecord:
		{
			STL_BW_ARBTABLE_RECORD_RESULTS	*pBWRR;
			STL_BW_ARBTABLE_RECORD			*pBWR = (STL_BW_ARBTABLE_RECORD*)mad.Data;

			switch ((int) pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = STL_BWARB_COMPONENTMASK_LID;
				pBWR->RID.LID = pQuery->InputValue.BwArbTableRecord.Lid;
				break;
			case InputTypeStlLidInternal:
				mad.SaHdr.ComponentMask = STL_BWARB_COMPONENTMASK_LID | STL_BWARB_COMPONENTMASK_INTERNAL;
				pBWR->RID.LID = pQuery->InputValue.BwArbTableRecord.Lid;
				pBWR->RID.Internal = 1;
				break;
			default:
				fprintf(stderr, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}

			pBWR->Reserved = 0;

			BSWAP_STL_BW_ARBTABLE_RECORD(pBWR);

			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_BW_ARBTABLE_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof (STL_BW_ARBTABLE_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) break;

			// Translate the data.
			pBWRR = (STL_BW_ARBTABLE_RECORD_RESULTS*)pQR->QueryResult;
			pBWR  = pBWRR->BwArbTableRecords;
			for (i=0; i< pBWRR->NumBwArbTableRecords; i++, pBWR++) {
				*pBWR =  * ((STL_BW_ARBTABLE_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_STL_BW_ARBTABLE_RECORD(pBWR);
			}
		}
		break;

	case OutputTypeStlPKeyTableRecord:  
		{   
			STL_PKEYTABLE_RECORD_RESULTS  *pPKRR;
			STL_P_KEY_TABLE_RECORD     *pPKR = (STL_P_KEY_TABLE_RECORD*)mad.Data;

			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_P_KEY_TABLE_RECORD);

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = STL_PKEYTABLE_RECORD_COMP_LID;
				pPKR->RID.LID = pQuery->InputValue.PKeyTableRecord.Lid;
				break;
			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}

			pPKR->Reserved = 0;
			BSWAP_STL_PARTITION_TABLE_RECORD(pPKR);

			fstatus = sa_query_common(&mad, &pRsp, sizeof (STL_P_KEY_TABLE_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) break;

			// Translate the data.
			pPKRR = (STL_PKEYTABLE_RECORD_RESULTS*)pQR->QueryResult;
			pPKR  = pPKRR->PKeyTableRecords;
			for (i=0; i< pPKRR->NumPKeyTableRecords; i++, pPKR++) {
				*pPKR =  * ((STL_P_KEY_TABLE_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_STL_PARTITION_TABLE_RECORD(pPKR);
			}
		}
		break;

	case OutputTypeStlLinearFDBRecord:
		{
			STL_LINEAR_FDB_RECORD_RESULTS *pLFRR;
			STL_LINEAR_FORWARDING_TABLE_RECORD *pLFR = (STL_LINEAR_FORWARDING_TABLE_RECORD*)mad.Data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = STL_LFT_RECORD_COMP_LID;
				pLFR->RID.LID = pQuery->InputValue.LinFdbTableRecord.Lid;
				break;
			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}

			pLFR->RID.Reserved = 0;

			BSWAP_STL_LINEAR_FORWARDING_TABLE_RECORD(pLFR);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_LINEAR_FWDTBL_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof (STL_LINEAR_FORWARDING_TABLE_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) break;

			// Translate the data.
			pLFRR = (STL_LINEAR_FDB_RECORD_RESULTS*)pQR->QueryResult;
			pLFR  = pLFRR->LinearFDBRecords;
			for (i=0; i< pLFRR->NumLinearFDBRecords; i++, pLFR++) {
				*pLFR =  * ((STL_LINEAR_FORWARDING_TABLE_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_STL_LINEAR_FORWARDING_TABLE_RECORD(pLFR);
			}
		}
		break;

	case OutputTypeStlHftRecord:
		{
			STL_HIERARCHICAL_FDB_RECORD_RESULTS *pHFTRR;
			STL_HIERARCHICAL_FORWARDING_TABLE_RECORD *pHFTR = (STL_HIERARCHICAL_FORWARDING_TABLE_RECORD*)mad.Data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = STL_HFT_RECORD_COMP_LID;
				pHFTR->RID.LID = pQuery->InputValue.HftRecord.Lid;
				break;
			default:
				fprintf(stderr, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}

			pHFTR->RID.Reserved1 = 0;
			pHFTR->RID.Reserved2 = 0;

			BSWAP_STL_HIERARCHICAL_FORWARDING_TABLE_RECORD(pHFTR);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_HIERARCHICAL_FWDTBL_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof (STL_HIERARCHICAL_FORWARDING_TABLE_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) break;

			// Translate the data.
			pHFTRR = (STL_HIERARCHICAL_FDB_RECORD_RESULTS*)pQR->QueryResult;
			pHFTR  = pHFTRR->HierarchicalFDBRecords;
			for (i=0; i< pHFTRR->NumHierarchicalFDBRecords; i++, pHFTR++) {
				*pHFTR =  * ((STL_HIERARCHICAL_FORWARDING_TABLE_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_STL_HIERARCHICAL_FORWARDING_TABLE_RECORD(pHFTR);
			}
		}
		break;

	case OutputTypeStlHftControlRecord:
		{
			STL_HIERARCHICAL_CONTROL_RECORD_RESULTS *pHFTRR;
			STL_HIERARCHICAL_CONTROL_RECORD *pHFTR = (STL_HIERARCHICAL_CONTROL_RECORD*)mad.Data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = STL_HFT_CONTROL_RECORD_COMP_LID;
				pHFTR->RID.LID = pQuery->InputValue.HftCtrlRecord.Lid;
				break;
			default:
				fprintf(stderr, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}

			BSWAP_STL_HIERARCHICAL_CONTROL_RECORD(pHFTR);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_HIERARCHICAL_CONTROL_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof (STL_HIERARCHICAL_CONTROL_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) break;

			// Translate the data.
			pHFTRR = (STL_HIERARCHICAL_CONTROL_RECORD_RESULTS*)pQR->QueryResult;
			pHFTR  = pHFTRR->HierarchicalControlRecords;
			for (i=0; i< pHFTRR->NumHierarchicalControlRecords; i++, pHFTR++) {
				*pHFTR =  * ((STL_HIERARCHICAL_CONTROL_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_STL_HIERARCHICAL_CONTROL_RECORD(pHFTR);
			}
		}
		break;

	case OutputTypeStlHftTableSelectRecord:
		{
			STL_HIERARCHICAL_TABLE_SELECT_RECORD_RESULTS *pHFTRR;
			STL_HIERARCHICAL_TABLE_SELECT_RECORD *pHFTR = (STL_HIERARCHICAL_TABLE_SELECT_RECORD*)mad.Data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = STL_HFT_TABLE_SELECT_RECORD_COMP_LID;
				pHFTR->RID.LID = pQuery->InputValue.HftTblSelRecord.Lid;
				break;
			default:
				fprintf(stderr, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}

			BSWAP_STL_HIERARCHICAL_TABLE_SELECT_RECORD(pHFTR);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_HIERARCHICAL_TABSEL_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof (STL_HIERARCHICAL_TABLE_SELECT_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) break;

			// Translate the data.
			pHFTRR = (STL_HIERARCHICAL_TABLE_SELECT_RECORD_RESULTS*)pQR->QueryResult;
			pHFTR  = pHFTRR->HierarchicalTableSelectRecords;
			for (i=0; i< pHFTRR->NumHierarchicalTableSelectRecords; i++, pHFTR++) {
				*pHFTR =  * ((STL_HIERARCHICAL_TABLE_SELECT_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_STL_HIERARCHICAL_TABLE_SELECT_RECORD(pHFTR);
			}
		}
		break;

	case OutputTypeStlHftTableControlRecord:
		{
			STL_HIERARCHICAL_TABLE_CONTROL_RECORD_RESULTS *pHFTRR;
			STL_HIERARCHICAL_TABLE_CONTROL_RECORD *pHFTR = (STL_HIERARCHICAL_TABLE_CONTROL_RECORD*)mad.Data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = STL_HFT_TABLE_CONTROL_RECORD_COMP_LID;
				pHFTR->RID.LID = pQuery->InputValue.HftTblCtrlRecord.Lid;
				break;
			default:
				fprintf(stderr, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}

			pHFTR->RID.Reserved1 = 0;

			BSWAP_STL_HIERARCHICAL_TABLE_CONTROL_RECORD(pHFTR);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_HIERARCHICAL_TABCTRL_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof (STL_HIERARCHICAL_TABLE_CONTROL_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) break;

			// Translate the data.
			pHFTRR = (STL_HIERARCHICAL_TABLE_CONTROL_RECORD_RESULTS*)pQR->QueryResult;
			pHFTR  = pHFTRR->HierarchicalTableControlRecords;
			for (i=0; i< pHFTRR->NumHierarchicalTableControlRecords; i++, pHFTR++) {
				*pHFTR =  * ((STL_HIERARCHICAL_TABLE_CONTROL_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_STL_HIERARCHICAL_TABLE_CONTROL_RECORD(pHFTR);
			}
		}
		break;

	case OutputTypeStlHftOverrideRecord:
		{
			STL_HIERARCHICAL_OVERRIDE_RECORD_RESULTS *pHFTRR;
			STL_HIERARCHICAL_OVERRIDE_RECORD *pHFTR = (STL_HIERARCHICAL_OVERRIDE_RECORD*)mad.Data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = STL_HFT_OVERRIDE_RECORD_COMP_LID;
				pHFTR->RID.LID = pQuery->InputValue.HftOverrideRecord.Lid;
				break;
			default:
				fprintf(stderr, "Query not supported by fequery: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}

			BSWAP_STL_HIERARCHICAL_OVERRIDE_RECORD(pHFTR, 1);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_HIER_OVERRIDE_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof (STL_HIERARCHICAL_OVERRIDE_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) break;

			// Translate the data.
			pHFTRR = (STL_HIERARCHICAL_OVERRIDE_RECORD_RESULTS*)pQR->QueryResult;
			pHFTR  = pHFTRR->HierarchicalOverrideRecords;
			for (i=0; i< pHFTRR->NumHierarchicalOverrideRecords; i++, pHFTR++) {
				*pHFTR =  * ((STL_HIERARCHICAL_OVERRIDE_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_STL_HIERARCHICAL_OVERRIDE_RECORD(pHFTR, 0);
			}
		}
		break;

	case OutputTypeStlHftBcamOverrideRecord:
		{
			STL_HIERARCHICAL_BCAM_OVERRIDE_RECORD_RESULTS *pHFTRR;
			STL_HIERARCHICAL_BCAM_OVERRIDE_RECORD *pHFTR = (STL_HIERARCHICAL_BCAM_OVERRIDE_RECORD*)mad.Data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = STL_HFT_OVERRIDE_RECORD_COMP_LID;
				pHFTR->RID.LID = pQuery->InputValue.HftOverrideRecord.Lid;
				break;
			default:
				fprintf(stderr, "Query not supported by fequery: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}

			BSWAP_STL_HIERARCHICAL_BCAM_OVERRIDE_RECORD(pHFTR, 1);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_HIER_BCAM_OVERRIDE_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof (STL_HIERARCHICAL_BCAM_OVERRIDE_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) break;

			// Translate the data.
			pHFTRR = (STL_HIERARCHICAL_BCAM_OVERRIDE_RECORD_RESULTS*)pQR->QueryResult;
			pHFTR  = pHFTRR->HierarchicalBcamOverrideRecords;
			for (i=0; i< pHFTRR->NumHierarchicalBcamOverrideRecords; i++, pHFTR++) {
				*pHFTR =  * ((STL_HIERARCHICAL_BCAM_OVERRIDE_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_STL_HIERARCHICAL_BCAM_OVERRIDE_RECORD(pHFTR, 0);
			}
		}
		break;

	case OutputTypeStlMCastFDBRecord:
		{
			STL_MCAST_FDB_RECORD_RESULTS *pMFRR;
			STL_MULTICAST_FORWARDING_TABLE_RECORD *pMFR = (STL_MULTICAST_FORWARDING_TABLE_RECORD*)mad.Data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = STL_MFTB_RECORD_COMP_LID;
				pMFR->RID.LID = pQuery->InputValue.McFdbTableRecord.Lid;
				break;
			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}

			pMFR->RID.u1.s.Reserved = 0;

			BSWAP_STL_MCFTB_RECORD(pMFR);
			MAD_SET_ATTRIB_ID(&mad, SA_ATTRIB_MCAST_FWDTBL_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof (STL_MULTICAST_FORWARDING_TABLE_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) break;

			// Translate the data.
			pMFRR = (STL_MCAST_FDB_RECORD_RESULTS*)pQR->QueryResult;
			pMFR  = pMFRR->MCastFDBRecords;
			for (i=0; i< pMFRR->NumMCastFDBRecords; i++, pMFR++) {
				*pMFR =  * ((STL_MULTICAST_FORWARDING_TABLE_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_STL_MCFTB_RECORD(pMFR);
			}
		}
		break;

	case OutputTypeStlVfInfoRecord:  
		{   
			STL_VFINFO_RECORD_RESULTS *pVFRR;
			STL_VFINFO_RECORD	*pVFR = (STL_VFINFO_RECORD*)mad.Data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypePKey:
				mad.SaHdr.ComponentMask = STL_VFINFO_REC_COMP_PKEY;
				pVFR->pKey = pQuery->InputValue.VfInfoRecord.PKey;
				break;
			case InputTypeSL:
				mad.SaHdr.ComponentMask = STL_VFINFO_REC_COMP_SL;
				pVFR->s1.slBase = pQuery->InputValue.VfInfoRecord.SL;
				break;
			case InputTypeServiceId:
				mad.SaHdr.ComponentMask = STL_VFINFO_REC_COMP_SERVICEID;
				pVFR->ServiceID = pQuery->InputValue.VfInfoRecord.ServiceId;
				break;
			case InputTypeMcGid:
				mad.SaHdr.ComponentMask = STL_VFINFO_REC_COMP_MGID;
				pVFR->MGID = pQuery->InputValue.VfInfoRecord.McGid;
				break;           
			case InputTypeIndex:
				mad.SaHdr.ComponentMask = STL_VFINFO_REC_COMP_INDEX;
				pVFR->vfIndex = pQuery->InputValue.VfInfoRecord.vfIndex;
				break;
			case InputTypeNodeDesc:
				mad.SaHdr.ComponentMask = STL_VFINFO_REC_COMP_NAME;
				memcpy(pVFR->vfName, pQuery->InputValue.VfInfoRecord.vfName,
					STL_VFABRIC_NAME_LEN);
				break;
			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}

			pVFR->rsvd1 = 0;
			pVFR->s1.rsvd2 = 0;
			pVFR->s1.rsvd3 = 0;
			pVFR->s1.rsvd4 = 0;
			pVFR->s1.rsvd5 = 0;
			pVFR->rsvd6 = 0;
			pVFR->rsvd7 = 0;
			pVFR->rsvd8 = 0;
			pVFR->rsvd9 = 0;
			pVFR->rsvd10 = 0;
			memset(pVFR->rsvd11, 0, sizeof(pVFR->rsvd11));

			BSWAP_STL_VFINFO_RECORD(pVFR);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_VF_INFO_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof(STL_VFINFO_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) break;

			// Translate the data.
			pVFRR = (STL_VFINFO_RECORD_RESULTS*)pQR->QueryResult;
			pVFR  = pVFRR->VfInfoRecords;
			for (i=0; i< pVFRR->NumVfInfoRecords; i++, pVFR++) {
				*pVFR =  * ((STL_VFINFO_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_STL_VFINFO_RECORD(pVFR);
			}
		}
		break;

	case OutputTypeStlFabricInfoRecord:
		{
			STL_FABRICINFO_RECORD_RESULT *pFIR;
			STL_FABRICINFO_RECORD *pFI;

			if (pQuery->InputType != InputTypeNoInput) {
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));

				fstatus = FINVALID_PARAMETER; goto done;
			}

			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_FABRICINFO_RECORD);
			MAD_SET_METHOD_TYPE(&mad, SUBN_ADM_GET);

			fstatus = sa_query_common(&mad, &pRsp, sizeof(STL_FABRICINFO_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) break;

			pFIR = (STL_FABRICINFO_RECORD_RESULT*)pQR->QueryResult;
			pFI = &pFIR->FabricInfoRecord;

			// There should only be one FabricInfoRecord result.
			if (pFIR->NumFabricInfoRecords > 0) {
				*pFI = *((STL_FABRICINFO_RECORD*)(GET_RESULT_OFFSET(pRsp, 0)));
				BSWAP_STL_FABRICINFO_RECORD(pFI);
			}
		}
		break;

	case OutputTypeStlQuarantinedNodeRecord:
		{
			STL_QUARANTINED_NODE_RECORD_RESULTS *pQNRR;
			STL_QUARANTINED_NODE_RECORD *pQNR = (STL_QUARANTINED_NODE_RECORD*)mad.Data;

			if(pQuery->InputType != InputTypeNoInput)
			{
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}

			BSWAP_STL_QUARANTINED_NODE_RECORD(pQNR);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_QUARANTINED_NODE_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof(STL_QUARANTINED_NODE_RECORD), &pQR, port);
			if(fstatus != FSUCCESS) break;

			// Translate the data
			pQNRR = (STL_QUARANTINED_NODE_RECORD_RESULTS*) pQR->QueryResult;
			pQNR = pQNRR->QuarantinedNodeRecords;

			for(i = 0; i < pQNRR->NumQuarantinedNodeRecords; i++, pQNR++)
			{
				*pQNR = * ((STL_QUARANTINED_NODE_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));

				BSWAP_STL_QUARANTINED_NODE_RECORD(pQNR);
			}
			break;
		}

	case OutputTypeStlCongInfoRecord:
		{
			STL_CONGESTION_INFO_RECORD_RESULTS *pRecResults;
			STL_CONGESTION_INFO_RECORD *pRec = (STL_CONGESTION_INFO_RECORD*)mad.Data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = CIR_COMPONENTMASK_COMP_LID;
				pRec->LID = pQuery->InputValue.CongInfoRecord.Lid;
				break;
			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}

			pRec->reserved = 0;

			BSWAP_STL_CONGESTION_INFO_RECORD(pRec);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_CONGESTION_INFO_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof(STL_CONGESTION_INFO_RECORD), &pQR, port);
			if(fstatus != FSUCCESS) break;

			// Translate the data
			pRecResults = (STL_CONGESTION_INFO_RECORD_RESULTS*)pQR->QueryResult;
			pRec = pRecResults->Records;

			for(i = 0; i < pRecResults->NumRecords; i++, pRec++)
			{
				*pRec = * ((STL_CONGESTION_INFO_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
                BSWAP_STL_CONGESTION_INFO_RECORD(pRec);
			}
			break;
		}
	case OutputTypeStlHfiCongControlExchRecord:
		{
			STL_HFI_CONGESTION_CONTROL_EXCHANGE_RECORD_RESULTS *pHFICongCtrlExchRecords; 
			STL_HFI_CONGESTION_CONTROL_EXCHANGE_RECORD *pHFCCE = (STL_HFI_CONGESTION_CONTROL_EXCHANGE_RECORD*)mad.Data;
			MAD_STATUS madStatus = {0};
			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = STL_HFICCER_COMPONENTMASK_COMP_LID;  //TODO: Assuming 1 means LID across all types of query. Need to understand more
				pHFCCE->RID.LID = pQuery->InputValue.HFICongControlExchgRecord.Lid;
				break;
			default:
				fprintf(stderr, "Query not supported by fequery: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}
			BSWAP_STL_HFI_CONGESTION_CONTROL_EXCHANGE_RECORD(pHFCCE);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_HFI_CONG_CTRL_EXCH_RECORD);
			MAD_SET_METHOD_TYPE(&mad, SUBN_ADM_GET);
			fstatus = sa_query_common(&mad, &pRsp, sizeof (STL_HFI_CONGESTION_CONTROL_EXCHANGE_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) break;
			MAD_GET_STATUS(pRsp, &madStatus);
			if (madStatus.AsReg16 !=0 ) break;
			pHFICongCtrlExchRecords = (STL_HFI_CONGESTION_CONTROL_EXCHANGE_RECORD_RESULTS*)pQR->QueryResult;
			pHFCCE  = pHFICongCtrlExchRecords->HFICongestionControlExchangeRecords;
			for (i=0; i< pHFICongCtrlExchRecords->NumHFICongControlExchangeRecords; i++, pHFCCE++) {
				*pHFCCE =  * ((STL_HFI_CONGESTION_CONTROL_EXCHANGE_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_STL_HFI_CONGESTION_CONTROL_EXCHANGE_RECORD(pHFCCE);
			}
		}
		break;
	case OutputTypeStlSwitchCongExchRecord:
		{
			STL_SWITCH_CONGESTION_EXCHANGE_RECORD_RESULTS *pRecResults;
			STL_SWITCH_CONGESTION_EXCHANGE_RECORD *pRec = (STL_SWITCH_CONGESTION_EXCHANGE_RECORD*)mad.Data;
			MAD_STATUS madStatus = {0};

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = SWCER_COMPONENTMASK_COMP_LID;
				pRec->RID.LID = pQuery->InputValue.SwCongExcgRecord.Lid;
				break;
			default:
				fprintf(stderr, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}
			memset(pRec->Reserved, 0, sizeof(pRec->Reserved));

			BSWAP_STL_SWITCH_CONGESTION_EXCHANGE_RECORD(pRec);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_SW_CONG_EXCH_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof(STL_SWITCH_CONGESTION_EXCHANGE_RECORD), &pQR, port);
			if(fstatus != FSUCCESS) break;
			MAD_GET_STATUS(pRsp, &madStatus);
			if (madStatus.AsReg16 !=0 ) break;

			// Translate the data
			pRecResults = (STL_SWITCH_CONGESTION_EXCHANGE_RECORD_RESULTS*)pQR->QueryResult;
			pRec = pRecResults->Records;

			for(i = 0; i < pRecResults->NumRecords; i++, pRec++)
			{
				*pRec = * ((STL_SWITCH_CONGESTION_EXCHANGE_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
                BSWAP_STL_SWITCH_CONGESTION_EXCHANGE_RECORD(pRec);
			}
			break;
		}

	case OutputTypeStlSwitchTelemExchRecord:
		{
			STL_SWITCH_TELEMETRY_EXCHANGE_RECORD_RESULTS *pRecResults;
			STL_SWITCH_TELEMETRY_EXCHANGE_RECORD *pRec = (STL_SWITCH_TELEMETRY_EXCHANGE_RECORD*)mad.Data;
			MAD_STATUS madStatus = {0};

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = SWCER_COMPONENTMASK_COMP_LID;
				pRec->RID.LID = pQuery->InputValue.SwTelemExcgRecord.Lid;
				break;
			default:
				fprintf(stderr, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}
			memset(pRec->Reserved, 0, sizeof(pRec->Reserved));

			BSWAP_STL_SWITCH_TELEMETRY_EXCHANGE_RECORD(pRec);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_SW_TELEM_EXCH_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof(STL_SWITCH_TELEMETRY_EXCHANGE_RECORD), &pQR, port);
			if(fstatus != FSUCCESS) break;
			MAD_GET_STATUS(pRsp, &madStatus);
			if (madStatus.AsReg16 !=0 ) break;

			// Translate the data
			pRecResults = (STL_SWITCH_TELEMETRY_EXCHANGE_RECORD_RESULTS*)pQR->QueryResult;
			pRec = pRecResults->Records;

			for(i = 0; i < pRecResults->NumRecords; i++, pRec++)
			{
				*pRec = * ((STL_SWITCH_TELEMETRY_EXCHANGE_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_STL_SWITCH_TELEMETRY_EXCHANGE_RECORD(pRec);
			}
			break;
		}
	case OutputTypeStlSwitchCongRecord:
		{
			STL_SWITCH_CONGESTION_SETTING_RECORD_RESULTS *pRecResults;
			STL_SWITCH_CONGESTION_SETTING_RECORD *pRec = (STL_SWITCH_CONGESTION_SETTING_RECORD*)mad.Data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = SWCSR_COMPONENTMASK_COMP_LID;
				pRec->LID = pQuery->InputValue.SwCongRecord.Lid;
				break;
			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}

			pRec->reserved = 0;

			BSWAP_STL_SWITCH_CONGESTION_SETTING_RECORD(pRec);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_SWITCH_CONG_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof(STL_SWITCH_CONGESTION_SETTING_RECORD), &pQR, port);
			if(fstatus != FSUCCESS) break;

			// Translate the data
			pRecResults = (STL_SWITCH_CONGESTION_SETTING_RECORD_RESULTS*)pQR->QueryResult;
			pRec = pRecResults->Records;

			for(i = 0; i < pRecResults->NumRecords; i++, pRec++)
			{
				*pRec = * ((STL_SWITCH_CONGESTION_SETTING_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
                BSWAP_STL_SWITCH_CONGESTION_SETTING_RECORD(pRec);
			}
			break;
		}

	case OutputTypeStlSwitchPortCongRecord:
		{
			STL_SWITCH_PORT_CONGESTION_SETTING_RECORD_RESULTS *pRecResults;
			STL_SWITCH_PORT_CONGESTION_SETTING_RECORD *pRec = (STL_SWITCH_PORT_CONGESTION_SETTING_RECORD*)mad.Data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = SWPCSR_COMPONENTMASK_COMP_LID;
				pRec->RID.LID = pQuery->InputValue.SwPortCongRecord.Lid;
				break;
			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}

			memset(pRec->Reserved, 0, sizeof(pRec->Reserved));

			BSWAP_STL_SWITCH_PORT_CONGESTION_SETTING_RECORD(pRec);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_SWITCH_PORT_CONG_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof(STL_SWITCH_PORT_CONGESTION_SETTING_RECORD), &pQR, port);
			if(fstatus != FSUCCESS) break;

			// Translate the data
			pRecResults = (STL_SWITCH_PORT_CONGESTION_SETTING_RECORD_RESULTS*)pQR->QueryResult;
			pRec = pRecResults->Records;

			for(i = 0; i < pRecResults->NumRecords; i++, pRec++)
			{
				*pRec = * ((STL_SWITCH_PORT_CONGESTION_SETTING_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
                BSWAP_STL_SWITCH_PORT_CONGESTION_SETTING_RECORD(pRec);
			}
			break;
		}

	case OutputTypeStlHFICongRecord:
		{
			STL_HFI_CONGESTION_SETTING_RECORD_RESULTS *pRecResults;
			STL_HFI_CONGESTION_SETTING_RECORD *pRec = (STL_HFI_CONGESTION_SETTING_RECORD*)mad.Data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = HCSR_COMPONENTMASK_COMP_LID;
				pRec->LID = pQuery->InputValue.HFICongRecord.Lid;
				break;
			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}

			pRec->reserved = 0;

			BSWAP_STL_HFI_CONGESTION_SETTING_RECORD(pRec);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_HFI_CONG_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof(STL_HFI_CONGESTION_SETTING_RECORD), &pQR, port);
			if(fstatus != FSUCCESS) break;

			// Translate the data
			pRecResults = (STL_HFI_CONGESTION_SETTING_RECORD_RESULTS*)pQR->QueryResult;
			pRec = pRecResults->Records;

			for(i = 0; i < pRecResults->NumRecords; i++, pRec++)
			{
				*pRec = * ((STL_HFI_CONGESTION_SETTING_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
                BSWAP_STL_HFI_CONGESTION_SETTING_RECORD(pRec);
			}
			break;
		}

	case OutputTypeStlHFICongCtrlRecord:
		{
			STL_HFI_CONGESTION_CONTROL_TABLE_RECORD_RESULTS *pRecResults;
			STL_HFI_CONGESTION_CONTROL_TABLE_RECORD *pRec = (STL_HFI_CONGESTION_CONTROL_TABLE_RECORD*)mad.Data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = HCCTR_COMPONENTMASK_COMP_LID;
				pRec->RID.LID = pQuery->InputValue.HFICongCtrlRecord.Lid;
				break;
			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}

			pRec->reserved = 0;

			BSWAP_STL_HFI_CONGESTION_CONTROL_TABLE_RECORD(pRec);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_HFI_CONG_CTRL_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof(STL_HFI_CONGESTION_CONTROL_TABLE_RECORD), &pQR, port);
			if(fstatus != FSUCCESS) break;

			// Translate the data
			pRecResults = (STL_HFI_CONGESTION_CONTROL_TABLE_RECORD_RESULTS*)pQR->QueryResult;
			pRec = pRecResults->Records;
            
			for(i = 0; i < pRecResults->NumRecords; i++, pRec++)
			{
				*pRec = * ((STL_HFI_CONGESTION_CONTROL_TABLE_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
                BSWAP_STL_HFI_CONGESTION_CONTROL_TABLE_RECORD(pRec);
			}
			break;
		}

    case OutputTypeStlBufCtrlTabRecord:
        {
			STL_BUFFER_CONTROL_TABLE_RECORD_RESULTS *pBCTRR;
			STL_BUFFER_CONTROL_TABLE_RECORD *pBCTR = (STL_BUFFER_CONTROL_TABLE_RECORD *)mad.Data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = BFCTRL_COMPONENTMASK_COMP_LID;
				pBCTR->RID.LID = pQuery->InputValue.BufCtrlTableRecord.Lid;
				break;
			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}

			memset(pBCTR->Reserved, 0, sizeof(pBCTR->Reserved));

			BSWAP_STL_BUFFER_CONTROL_TABLE_RECORD(pBCTR);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_BUFF_CTRL_TAB_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof (STL_BUFFER_CONTROL_TABLE_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) goto done;

			// Translate the data.
			pBCTRR = (STL_BUFFER_CONTROL_TABLE_RECORD_RESULTS*)pQR->QueryResult;
			pBCTR = pBCTRR->BufferControlRecords;
			for (i=0; i< pBCTRR->NumBufferControlRecords; i++, pBCTR++) {
				*pBCTR =  * ((STL_BUFFER_CONTROL_TABLE_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_STL_BUFFER_CONTROL_TABLE_RECORD(pBCTR);
			}
			break;
        }
	case OutputTypeStlCableInfoRecord:
		{
			STL_CABLE_INFO_RECORD_RESULTS *pCIRR;
			STL_CABLE_INFO_RECORD *pCIR = (STL_CABLE_INFO_RECORD *)mad.Data;
		
			switch (pQuery->InputType) {
				case InputTypeNoInput:
					break;
				case InputTypeLid:
					mad.SaHdr.ComponentMask |= STL_CIR_COMP_LID;
					pCIR->LID = pQuery->InputValue.CableInfoRecord.Lid;
					break;
				default:
					OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
							iba_sd_query_input_type_msg(pQuery->InputType),
							iba_sd_query_result_type_msg(pQuery->OutputType));
					fstatus = FINVALID_PARAMETER; goto done;
					break;
			}

			pCIR->Reserved = 0;

			// Default values.
			mad.SaHdr.ComponentMask |= STL_CIR_COMP_LEN | STL_CIR_COMP_ADDR;
			pCIR->Length = STL_CABLE_INFO_PAGESZ - 1;
			pCIR->u1.s.Address = STL_CIB_STD_HIGH_PAGE_ADDR;

			BSWAP_STL_CABLE_INFO_RECORD(pCIR);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_CABLE_INFO_RECORD);
			
			fstatus = sa_query_common(&mad, &pRsp, sizeof(STL_CABLE_INFO_RECORD), &pQR, port);
			if (fstatus != FSUCCESS) goto done;

			pCIRR = (STL_CABLE_INFO_RECORD_RESULTS *)pQR->QueryResult;
			pCIR = pCIRR->CableInfoRecords;
			for (i=0; i < pCIRR->NumCableInfoRecords; ++i, pCIR++) {
				*pCIR = *((STL_CABLE_INFO_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_STL_CABLE_INFO_RECORD(pCIR);
			}
			break;
		}
    case OutputTypeStlPortGroupRecord:
		{
			STL_PORT_GROUP_TABLE_RECORD_RESULTS *pRecResults;
			STL_PORT_GROUP_TABLE_RECORD *pRec = (STL_PORT_GROUP_TABLE_RECORD*)mad.Data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = STL_PGTB_RECORD_COMP_LID;
				pRec->RID.LID = pQuery->InputValue.PortGroupRecord.Lid;
				break;
			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}
			pRec->RID.Reserved = 0;
			pRec->Reserved2 = 0;

			BSWAP_STL_PORT_GROUP_TABLE_RECORD(pRec);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_PORTGROUP_TABLE_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof(STL_PORT_GROUP_TABLE_RECORD), &pQR, port);
			if(fstatus != FSUCCESS) break;

			// Translate the data
			pRecResults = (STL_PORT_GROUP_TABLE_RECORD_RESULTS*)pQR->QueryResult;
			pRec = pRecResults->Records;
            
			for(i = 0; i < pRecResults->NumRecords; i++, pRec++)
			{
				*pRec = * ((STL_PORT_GROUP_TABLE_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
                BSWAP_STL_PORT_GROUP_TABLE_RECORD(pRec);
			}
			break;
		}
    case OutputTypeStlPortGroupFwdRecord:
		{
			STL_PORT_GROUP_FORWARDING_TABLE_RECORD_RESULTS *pRecResults;
			STL_PORT_GROUP_FORWARDING_TABLE_RECORD *pRec = (STL_PORT_GROUP_FORWARDING_TABLE_RECORD*)mad.Data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = STL_PGFWDTB_RECORD_COMP_LID;
				pRec->RID.LID = pQuery->InputValue.PortGroupFwdRecord.Lid;
				break;
			default:
				OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; goto done;
			}

			pRec->RID.u1.s.Reserved = 0;

			BSWAP_STL_PORT_GROUP_FORWARDING_TABLE_RECORD(pRec);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_PGROUP_FWDTBL_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof(STL_PORT_GROUP_FORWARDING_TABLE_RECORD), &pQR, port);
			if(fstatus != FSUCCESS) break;

			// Translate the data
			pRecResults = (STL_PORT_GROUP_FORWARDING_TABLE_RECORD_RESULTS*)pQR->QueryResult;
			pRec = pRecResults->Records;

			for(i = 0; i < pRecResults->NumRecords; i++, pRec++)
			{
				*pRec = * ((STL_PORT_GROUP_FORWARDING_TABLE_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
                BSWAP_STL_PORT_GROUP_FORWARDING_TABLE_RECORD(pRec);
			}
			break;
		}

	case OutputTypeStlDeviceGroupMemberRecord:
		{
			STL_DEVICE_GROUP_MEMBER_RECORD_RESULTS *pRecResults;
			STL_DEVICE_GROUP_MEMBER_RECORD *pRec = (STL_DEVICE_GROUP_MEMBER_RECORD*)mad.Data;

			switch (pQuery->InputType) {

			case InputTypeNoInput:
				mad.SaHdr.ComponentMask = 0;
				break;
			case InputTypeLid:
				mad.SaHdr.ComponentMask = STL_DEVICE_GROUP_COMPONENTMASK_LID;
				pRec->LID = pQuery->InputValue.DgGrpMemberRecord.Lid;
				break;
			case InputTypePortGuid:
				mad.SaHdr.ComponentMask = STL_DEVICE_GROUP_COMPONENTMASK_GUID;
				pRec->GUID = pQuery->InputValue.DgGrpMemberRecord.Guid;
				break;
			case InputTypeNodeDesc:
				mad.SaHdr.ComponentMask = STL_DEVICE_GROUP_COMPONENTMASK_NODEDESC;
				memcpy(pRec->NodeDescription.NodeString, pQuery->InputValue.DgGrpMemberRecord.NodeDesc,
					STL_NODE_DESCRIPTION_ARRAY_SIZE);
				break;
			case InputTypeDeviceGroup:
				mad.SaHdr.ComponentMask = STL_DEVICE_GROUP_COMPONENTMASK_DGNAME;
				memcpy(pRec->DeviceGroupName, pQuery->InputValue.DgGrpMemberRecord.DeviceGroup,
					MAX_DG_NAME);
				break;
			default:
				fprintf(stderr, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; 
				goto done;
			}

			BSWAP_STL_DEVICE_GROUP_MEMBER_RECORD(pRec);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_DG_MEMBER_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof(STL_DEVICE_GROUP_MEMBER_RECORD), &pQR, port);
			if(fstatus != FSUCCESS) break;

			// Translate the data
			pRecResults = (STL_DEVICE_GROUP_MEMBER_RECORD_RESULTS*)pQR->QueryResult;
			pRec = pRecResults->Records;

			for(i = 0; i < pRecResults->NumRecords; i++, pRec++)
			{
				*pRec = * ((STL_DEVICE_GROUP_MEMBER_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_STL_DEVICE_GROUP_MEMBER_RECORD(pRec);
			}
			break;
		}

	case OutputTypeStlDeviceGroupNameRecord:
		{
			STL_DEVICE_GROUP_NAME_RECORD_RESULTS *pRecResults;
			STL_DEVICE_GROUP_NAME_RECORD *pRec = (STL_DEVICE_GROUP_NAME_RECORD*)mad.Data;

			switch (pQuery->InputType) {
			case InputTypeNoInput:
				mad.SaHdr.ComponentMask = 0;
				break;
			default:
				fprintf(stderr, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER; 
				goto done;
			}

			BSWAP_STL_DEVICE_GROUP_NAME_RECORD(pRec);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_DG_NAME_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof(STL_DEVICE_GROUP_NAME_RECORD), &pQR, port);
			if(fstatus != FSUCCESS) break;

			// Translate the data
			pRecResults = (STL_DEVICE_GROUP_NAME_RECORD_RESULTS*)pQR->QueryResult;
			pRec = pRecResults->Records;

			for(i = 0; i < pRecResults->NumRecords; i++, pRec++)
			{
				*pRec = * ((STL_DEVICE_GROUP_NAME_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_STL_DEVICE_GROUP_NAME_RECORD(pRec);
			}
			break;
		}

	case OutputTypeStlDeviceTreeMemberRecord:
		{
			STL_DEVICE_TREE_MEMBER_RECORD_RESULTS *pRecResults;
			STL_DEVICE_TREE_MEMBER_RECORD *pRec = (STL_DEVICE_TREE_MEMBER_RECORD*)mad.Data;

			switch (pQuery->InputType) {

			case InputTypeNoInput:
				mad.SaHdr.ComponentMask = 0;
				break;

			case InputTypeLid:
				mad.SaHdr.ComponentMask = STL_DEVICE_TREE_COMPONENTMASK_LID;
				pRec->LID = pQuery->InputValue.DgTreeMemberRecord.Lid;
				break;
			default:
				fprintf(stderr, "Query not supported by opamgt: Input=%s, Output=%s\n",
						iba_sd_query_input_type_msg(pQuery->InputType),
						iba_sd_query_result_type_msg(pQuery->OutputType));
				fstatus = FINVALID_PARAMETER;
				goto done;
			}

			BSWAP_STL_DEVICE_TREE_MEMBER_RECORD(pRec);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_DT_MEMBER_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof(STL_DEVICE_TREE_MEMBER_RECORD), &pQR, port);
			if(fstatus != FSUCCESS) break;

			// Translate the data
			pRecResults = (STL_DEVICE_TREE_MEMBER_RECORD_RESULTS*)pQR->QueryResult;
			pRec = pRecResults->Records;

			for(i = 0; i < pRecResults->NumRecords; i++, pRec++)
			{
				*pRec = * ((STL_DEVICE_TREE_MEMBER_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_STL_DEVICE_TREE_MEMBER_RECORD(pRec);
			}
			break;
		}
	case OutputTypeStlSwitchCostRecord:
		{
			STL_SWITCH_COST_RECORD_RESULTS	*pSCR;
			STL_SWITCH_COST_RECORD			*pSC = (STL_SWITCH_COST_RECORD *)mad.Data;

			switch(pQuery->InputType) {
				case InputTypeNoInput:
					break;
				case InputTypeLid:
					mad.SaHdr.ComponentMask = STL_SWITCH_COST_REC_COMP_SLID;
					pSC->SLID = pQuery->InputValue.SwitchCostRecord.Lid;
					break;
				default:
					OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
							iba_sd_query_input_type_msg(pQuery->InputType),
							iba_sd_query_result_type_msg(pQuery->OutputType));
					fstatus = FINVALID_PARAMETER; goto done;
			}

			BSWAP_STL_SWITCH_COST_RECORD(pSC);
			MAD_SET_ATTRIB_ID(&mad, STL_SA_ATTR_SWITCH_COST_RECORD);

			fstatus = sa_query_common(&mad, &pRsp, sizeof(STL_SWITCH_COST_RECORD), &pQR, port);
			if(fstatus != FSUCCESS) break;

			pSCR = (STL_SWITCH_COST_RECORD_RESULTS*)pQR->QueryResult;
			pSC = pSCR->Records;

			for(i = 0; i < pSCR->NumRecords; ++i, ++pSC)
			{
				*pSC = *((STL_SWITCH_COST_RECORD*)(GET_RESULT_OFFSET(pRsp, i)));
				BSWAP_STL_SWITCH_COST_RECORD(pSC);
			}
			break;
		}

	default:
		OMGT_OUTPUT_ERROR(port, "Query not supported by opamgt: Input=%s, Output=%s\n",
				iba_sd_query_input_type_msg(pQuery->InputType),
				iba_sd_query_result_type_msg(pQuery->OutputType));
		fstatus = FINVALID_PARAMETER; goto done;
		break;
	}

done:
	// Common place to print error for PKEY mismatch
	if (fstatus == FPROTECTION) {
		OMGT_OUTPUT_ERROR(port, "Unable to send query, requires full management PKEY\n");
	}
	if (pRsp!=NULL) {
		free (pRsp);
	}
	pRsp = NULL;
	*ppQueryResult = pQR;

	DBG_EXIT_FUNC(port);

	return fstatus;
}

/* omgt_query_sa
 *
 * All SA queries are sent through this path. This function performs a test of
 * SA reachability before sending the main query. If the FM's reachability is
 * not operational, a request for a ClassPortInfo with a small timeout
 * (defaulted to 250ms in lower layer) is sent. Only after determining the SA
 * is reachable is the main query sent. All other queries currently default to
 * a timeout of 20s with 3 retires. Sending the CPI first allows us to do a
 * quick ping and avoid long timeouts when SA is unreachable.
 *
 * if pQuery and ppQueryResult are input NULL, only a reachability test will be
 * performed with no main query.
 *
 */
FSTATUS omgt_query_sa(struct omgt_port *port, OMGT_QUERY *pQuery,
	struct _QUERY_RESULT_VALUES **ppQueryResult)
{
	FSTATUS fstatus = FSUCCESS;

	if (port == NULL)
		return FINVALID_PARAMETER;

	if (port->sa_service_state != OMGT_SERVICE_STATE_OPERATIONAL && !port->is_oob_enabled) {
		QUERY_RESULT_VALUES *cpi_query_result = NULL;
		OMGT_QUERY cpi_query;
		cpi_query.InputType = InputTypeNoInput;
		cpi_query.OutputType = OutputTypeStlClassPortInfo;
		fstatus = omgt_query_sa_internal(port, &cpi_query, &cpi_query_result);

		if (fstatus == FSUCCESS) {
			port->sa_service_state = OMGT_SERVICE_STATE_OPERATIONAL;
			STL_CLASS_PORT_INFO *pClassPortInfo = NULL;
			pClassPortInfo = &((STL_CLASS_PORT_INFO_RESULT *)cpi_query_result->QueryResult)->ClassPortInfo;
			port->sa_capmask2 = pClassPortInfo->u1.s.CapMask2;
			if (pQuery != NULL && ppQueryResult != NULL &&
				pQuery->OutputType == OutputTypeStlClassPortInfo &&
				pQuery->InputType == InputTypeNoInput && cpi_query_result != NULL) {
				/* If request is a ClassPortInfo Query, then just return with results */
				*ppQueryResult = cpi_query_result;
				return FSUCCESS;
			}
		} else if (fstatus == FTIMEOUT || fstatus == FNOT_DONE){
			OMGT_OUTPUT_ERROR(port, "SA nonresponsive. SA Service State refresh failed:  %s.\n", omgt_status_totext(fstatus));
			port->sa_service_state = OMGT_SERVICE_STATE_DOWN;
			/* If SA is down assume PA is down */
			port->pa_service_state = OMGT_SERVICE_STATE_DOWN;
		} else {
			OMGT_OUTPUT_ERROR(port, "SA nonresponsive. SA Service State refresh failed: %s.\n", omgt_status_totext(fstatus));
			port->sa_service_state = OMGT_SERVICE_STATE_UNKNOWN;
			port->pa_service_state = OMGT_SERVICE_STATE_UNKNOWN;
		}
		omgt_free_query_result_buffer(cpi_query_result);
	}

	if (fstatus == FSUCCESS && pQuery != NULL && ppQueryResult != NULL) {
		fstatus = omgt_query_sa_internal(port, pQuery, ppQueryResult);
		if (fstatus == FTIMEOUT || fstatus ==  FNOT_DONE) {
			OMGT_OUTPUT_ERROR(port, "Query Failed on response: %s.\n", omgt_status_totext(fstatus));
			port->sa_service_state = OMGT_SERVICE_STATE_DOWN;
			/* If SA is down assume PA is down */
			port->pa_service_state = OMGT_SERVICE_STATE_DOWN;
		} else if (fstatus != FSUCCESS) {
			OMGT_OUTPUT_ERROR(port, "Query Failed: %s. \n", omgt_status_totext(fstatus));
		}
	}

	return fstatus;
}
