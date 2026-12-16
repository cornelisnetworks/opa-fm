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

#ifndef __IBA_STL_PM_H__
#define __IBA_STL_PM_H__

#include "iba/ib_generalServices.h"
#include "iba/stl_types.h"
#include "iba/stl_pa_types.h"
#include "iba/stl_helper.h"

#if defined (__cplusplus)
extern "C" {
#endif

#include "iba/public/ipackon.h"

/*
 * Defines 
 */

#define STL_PM_CLASS_VERSION					0x80 	/* Performance Management version */

#define STL_PM_ATTRIB_ID_CLASS_PORTINFO			0x01
#define STL_PM_ATTRIB_ID_PORT_STATUS			0x40
#define STL_PM_ATTRIB_ID_CLEAR_PORT_STATUS		0x41
#define STL_PM_ATTRIB_ID_DATA_PORT_COUNTERS		0x42
#define STL_PM_ATTRIB_ID_ERROR_PORT_COUNTERS	0x43
#define STL_PM_ATTRIB_ID_ERROR_INFO				0x44

/* New Attributes Introduced in Gen2 */
#define STL_PM_ATTRIB_ID_FREQUENT_COUNTERS		0x45
#define STL_PM_ATTRIB_ID_INFREQUENT_COUNTERS	0x46
#define STL_PM_ATTRIB_ID_ALL_COUNTERS			0x47
/*
 * IBTA A18.6 VPortCounters (Table 659): attribute ID 0x0040, AttributeModifier 0.
 * This is the SAME value as STL_PM_ATTRIB_ID_PORT_STATUS, so the AttributeID
 * alone does not identify the attribute and the two must never be used as
 * labels of the same switch().
 * Note: To avoid this issue in STL, the attribute ID will be 0x0048.
 *
 * A responder tells them apart as follows:
 *   - Set(0x48)                 -> VPortCounters (PortStatus has no Set;
 *                                  clearing uses CLEAR_PORT_STATUS 0x41)
 *   - Get(0x48), modifier == 0  -> VPortCounters (A18 Table 664 requires 0)
 *   - Get(0x40), modifier != 0  -> PortStatus (modifier bits 31:24 carry the
 *                                  port count, always >= 1)
 */
#define STL_PM_ATTRIB_ID_VPORT_COUNTERS			0x48

/* if AllPortSelect capability, use this as PortNum to operate on all ports */
#define PM_ALL_PORT_SELECT 0xff

enum PM_VLs {
	PM_VL0 = 0,
	PM_VL1 = 1,
	PM_VL2 = 2,
	PM_VL3 = 3,
	PM_VL4 = 4,
	PM_VL5 = 5,
	PM_VL6 = 6,
	PM_VL7 = 7,
	PM_VL8 = 8,
	PM_VL15 = 9,
	MAX_PM_VLS = 10
};
static __inline uint32 vl_to_idx(uint32 vl) {
	DEBUG_ASSERT(vl < PM_VL15 || vl == 15);
	if (vl >= PM_VL15) return (uint32)PM_VL15;
	return vl;
}
static __inline uint32 idx_to_vl(uint32 idx) {
	DEBUG_ASSERT(idx < MAX_PM_VLS);
	if (idx >= PM_VL15) return 15;
	return idx;
}

/* PortXmitData and PortRcvData are in units of flits (8 bytes) */
#define FLITS_PER_MiB ((uint64)1024*(uint64)1024/(uint64)8)
#define FLITS_PER_MB ((uint64)1000*(uint64)1000/(uint64)8)

#define FLITS_PER_LTP ((uint64)16)
#define LTPS_PER_MiB (FLITS_PER_MiB/FLITS_PER_LTP)
#define LTPS_PER_MB (FLITS_PER_MB/FLITS_PER_LTP)

/* MAD status codes for PM */
#define STL_PM_STATUS_REQUEST_TOO_LARGE			0x0100	/* response can't fit in a single MAD */
#define STL_PM_STATUS_NUMBLOCKS_INCONSISTENT	0x0200	/* attribute modifier number of blocks inconsistent with number of ports/blocks in MAD */
#define STL_PM_STATUS_OPERATION_FAILED			0x0300	/* an operation (such as clear counters) requested of the agent failed */

/* ClassPortInfo Capability bits */
/* Bit 2 of STL_CLASS_PORT_INFO.u1.s.CapMask2 per IBTA A18.6 Table 661. */
#define STL_PM_CPI_CAPMASK2_IS_VIRTUALIZATION_SUPPORTED 0x00000004

typedef STL_FIELDUNION2(STL_PM_CPI_CAPMASK2, 32,
	Reserved : 27,
	RespTimeValue : 5);

#define STL_PM_CPI_CAPMASK_NODECLOCKS 0x8000

typedef STL_FIELDUNION2(STL_PM_CPI_CAPMASK, 16,
	IsNodeClocksSupported : 1,
	Reserved : 15);

static __inline void
StlPmClassPortInfoCapMask(char buf[80], uint16 cmask)
{
	if (!cmask) {
		snprintf(buf, 80, "-");
	} else {

		snprintf(buf, 80, "%s%s%s%s",
			(cmask & STL_CLASS_PORT_CAPMASK_TRAP) ? "Trap " : "",
			(cmask & STL_CLASS_PORT_CAPMASK_NOTICE) ? "Notice " : "",
			(cmask & STL_CLASS_PORT_CAPMASK_CM2) ? "CapMask2 " : "",
			/* */
			(cmask & STL_PM_CPI_CAPMASK_NODECLOCKS) ? "NodeClks " : "");
	}
}
static __inline void
StlPmClassPortInfoCapMask2(char buf[80], uint32 cmask)
{
	if (!cmask) {
		snprintf(buf, 80, "-");
	} else {
		snprintf(buf, 80, "%s",
			(cmask & STL_PM_CPI_CAPMASK2_IS_VIRTUALIZATION_SUPPORTED) ? "Virt " : "");
	}
}
static __inline const char *
StlPmMadMethodToText(uint8 method) {
	switch (method) {
	case MMTHD_GET: return "Get";
	case MMTHD_SET: return "Set";
	case MMTHD_GET_RESP: return "GetResp";
	default: return "Unknown";
	}
}
static __inline const char *
StlPmMadAttributeToText(uint16 aid) {
	switch (aid) {
	case STL_PM_ATTRIB_ID_CLASS_PORTINFO: return "ClassPortInfo";
	case STL_PM_ATTRIB_ID_PORT_STATUS: return "PortStatus";
	case STL_PM_ATTRIB_ID_CLEAR_PORT_STATUS: return "ClearPortStatus";
	case STL_PM_ATTRIB_ID_DATA_PORT_COUNTERS: return "DataPortCounters";
	case STL_PM_ATTRIB_ID_ERROR_PORT_COUNTERS: return "ErrorportCounters";
	case STL_PM_ATTRIB_ID_ERROR_INFO: return "ErrorInfo";
	case STL_PM_ATTRIB_ID_VPORT_COUNTERS: return "VPortCounters";
	case STL_PM_ATTRIB_ID_FREQUENT_COUNTERS: return "FrequentCounters";
	case STL_PM_ATTRIB_ID_INFREQUENT_COUNTERS: return "InFrequentCounters";
	case STL_PM_ATTRIB_ID_ALL_COUNTERS: return "AllCounters";
	default: return "Unknown";
	}
}

/* MAD structure definitions */
typedef struct _STL_PERF_MAD {
	MAD_COMMON	common;				/* Generic MAD Header */

	uint8		PerfData[STL_GS_DATASIZE];	/* Performance Management Data */
} PACK_SUFFIX STL_PERF_MAD, *PSTL_PERF_MAD;


/* STL Port Counters - small request, large response */
typedef struct _STL_Port_Status_Req {
	uint8	PortNumber;
	uint8	Reserved[3];;
	uint32	VLSelectMask;
} PACK_SUFFIX STLPortStatusReq, STL_PORT_STATUS_REQ;

typedef struct _STL_Port_Status_Rsp {
	uint8	PortNumber;
	uint8	Reserved[3];
	uint32	VLSelectMask;
	uint64	PortXmitData;
	uint64	PortRcvData;
	uint64	PortXmitPkts;
	uint64	PortRcvPkts;
	uint64	PortMulticastXmitPkts;
	uint64	PortMulticastRcvPkts;
	uint64	PortXmitWait;
	uint64	SwPortCongestion;
	uint64	PortRcvFECN;
	uint64	PortRcvBECN;
	uint64	PortXmitTimeCong;
	uint64	PortXmitWastedBW;
	uint64	PortXmitWaitData;
		
	uint64	PortRcvBubble;
	uint64	PortMarkFECN;
	uint64	PortRcvConstraintErrors;
	uint64	PortRcvSwitchRelayErrors;
	uint64	PortXmitDiscards;
	uint64	PortXmitConstraintErrors;
	uint64	PortRcvRemotePhysicalErrors;
	uint64	LocalLinkIntegrityErrors;
	uint64	PortRcvErrors;
	uint64	ExcessiveBufferOverruns;
	uint64	FMConfigErrors;
	uint32	LinkErrorRecovery;
	uint32	LinkDowned;
	uint8	UncorrectableErrors;
	union {
		uint8	AsReg8;
		struct { IB_BITFIELD2(uint8,
				Reserved : 5,
				LinkQualityIndicator : 3)
		} PACK_SUFFIX s;
	} lq;
	uint8	Reserved2[6];
	struct _vls_pctrs {
		uint64	PortVLXmitData;
		uint64	PortVLRcvData;
		uint64	PortVLXmitPkts;
		uint64	PortVLRcvPkts;
		uint64	PortVLXmitWait;
		uint64	SwPortVLCongestion;
		uint64	PortVLRcvFECN;
		uint64	PortVLRcvBECN;
		uint64	PortVLXmitTimeCong;
		uint64	PortVLXmitWastedBW;
		uint64	PortVLXmitWaitData;
		uint64	PortVLRcvBubble;
		uint64	PortVLMarkFECN;
		uint64	PortVLXmitDiscards;
	} VLs[1]; /* n defined by number of bits in VLSelectmask */
} PACK_SUFFIX STLPortStatusRsp, STL_PORT_STATUS_RSP;

typedef struct _STL_Clear_Port_Status {
	uint64	PortSelectMask[4];
	CounterSelectMask_t CounterSelectMask;
} PACK_SUFFIX STLClearPortStatus, STL_CLEAR_PORT_STATUS;

/* IBTA A18.6 Table 662 VPortCounters attribute. */
typedef struct _STL_VPORT_COUNTERS {
	uint16	Reserved;					/* offset 0,   16 bits, RO */
	uint16	CounterSelect;				/* offset 16,  16 bits, RW, Set-only reset bitmask, ignored on Get.
									 * Bit 0 - PortXmitData
									 * Bit 1 - PortRcvData
									 * Bit 2 - PortXmitPkts
									 * Bit 3 - PortRcvPkts
									 * Bit 4 - PortUnicastXmitPkts
									 * Bit 5 - PortUnicastRcvPkts
									 * Bit 6 - PortMultiCastXmitPkts
									 * Bit 7 - PortMultiCastRcvPkts
									 * Bit 8 - PortRelayErrors
									 * Bits 9-15 - Reserved */
	uint64	PortXmitData;				/* offset 32,  64 bits, Optional */
	uint64	PortRcvData;					/* offset 96,  64 bits, Optional */
	uint64	PortXmitPkts;					/* offset 160, 64 bits, Optional */
	uint64	PortRcvPkts;					/* offset 224, 64 bits, Optional */
	uint64	PortUnicastXmitPkts;		/* offset 288, 64 bits, Mandatory */
	uint64	PortUnicastRcvPkts;		/* offset 352, 64 bits, Mandatory */
	uint64	PortMultiCastXmitPkts;		/* offset 416, 64 bits, Mandatory */
	uint64	PortMultiCastRcvPkts;		/* offset 480, 64 bits, Mandatory */
	uint64	PortRelayErrors;				/* offset 544, 64 bits, Mandatory; no physical-port PMA equivalent */
	uint8	Reserved2[116];				/* offset 608, 928 bits = 116 bytes, RO */
} PACK_SUFFIX STL_VPORT_COUNTERS, *PSTL_VPORT_COUNTERS;

/* The adders are added to the resolutions before performing the shift operation */
#define RES_ADDER_LLI 8
#define RES_ADDER_LER 2

/* STL Data Port Counters - small request, bigger response */
typedef struct _STL_Data_Port_Counters_Req {
	uint64	PortSelectMask[4];				/* signifies for which ports the PMA is to respond */
	uint32	VLSelectMask;					/* signifies for which VLs the PMA is to respond */
	union {
		uint32 AsReg32;
		struct { IB_BITFIELD3(uint32,
			Reserved : 24,
			LocalLinkIntegrityResolution : 4,	/* The PMA shall interpret the resolution fields as indicators of how many bits to right-shift */
			LinkErrorRecoveryResolution : 4)	/* the corresponding counters before adding them to the PortErrorCounterSummary */
		} PACK_SUFFIX s;
	} res;
} PACK_SUFFIX STLDataPortCountersReq, STL_DATA_PORT_COUNTERS_REQ;

struct _vls_dpctrs {
	uint64	PortVLXmitData;
	uint64	PortVLRcvData;
	uint64	PortVLXmitPkts;
	uint64	PortVLRcvPkts;
	uint64	PortVLXmitWait;
	uint64	SwPortVLCongestion;
	uint64	PortVLRcvFECN;
	uint64	PortVLRcvBECN;
	uint64	PortVLXmitTimeCong;
	uint64	PortVLXmitWastedBW;
	uint64	PortVLXmitWaitData;
	uint64	PortVLRcvBubble;
	uint64	PortVLMarkFECN;
};
 
struct _port_dpctrs {
	uint8	PortNumber;
	uint8	Reserved[3];
	union {
		uint32 AsReg32;
		struct { IB_BITFIELD2(uint32,
			Reserved : 29,
			LinkQualityIndicator : 3)
		} PACK_SUFFIX s;
	} lq;
	uint64	PortXmitData;
	uint64	PortRcvData;
	uint64	PortXmitPkts;
	uint64	PortRcvPkts;
	uint64	PortMulticastXmitPkts;
	uint64	PortMulticastRcvPkts;
	uint64	PortXmitWait;
	uint64	SwPortCongestion;
	uint64	PortRcvFECN;
	uint64	PortRcvBECN;
	uint64	PortXmitTimeCong;
	uint64	PortXmitWastedBW;
	uint64	PortXmitWaitData;
	uint64	PortRcvBubble;
	uint64	PortMarkFECN;
	uint64	PortErrorCounterSummary;		/* sum of all error counters for port */
	struct _vls_dpctrs VLs[1];							/* actual array size defined by number of bits in VLSelectmask */
};

typedef struct _STL_Data_Port_Counters_Rsp {
	uint64	PortSelectMask[4];
	uint32	VLSelectMask;
	union {
		uint32 AsReg32;
		struct { IB_BITFIELD3(uint32,
			Reserved : 24,
			LocalLinkIntegrityResolution : 4,
			LinkErrorRecoveryResolution : 4)
		} PACK_SUFFIX s;
	} res;
	struct _port_dpctrs Port[1];								/* actual array size defined by number of ports in attribute modifier */
} PACK_SUFFIX STLDataPortCountersRsp, STL_DATA_PORT_COUNTERS_RSP;

/* STL Error Port Counters - small request, bigger response */

typedef struct _STL_Error_Port_Counters_Req {
	uint64	PortSelectMask[4];				/* signifies for which ports the PMA is to respond */
	uint32	VLSelectMask;					/* signifies for which VLs the PMA is to respond */
	uint32	Reserved;
} PACK_SUFFIX STLErrorPortCountersReq, STL_ERROR_PORT_COUNTERS_REQ;

struct _vls_epctrs {
	uint64	PortVLXmitDiscards;
};
struct _port_epctrs {
	uint8	PortNumber;
	uint8	Reserved[7];
	uint64	PortRcvConstraintErrors;
	uint64	PortRcvSwitchRelayErrors;
	uint64	PortXmitDiscards;
	uint64	PortXmitConstraintErrors;
	uint64	PortRcvRemotePhysicalErrors;
	uint64	LocalLinkIntegrityErrors;
	uint64	PortRcvErrors;
	uint64	ExcessiveBufferOverruns;
	uint64	FMConfigErrors;
	uint32	LinkErrorRecovery;
	uint32	LinkDowned;
	uint8	UncorrectableErrors;
	uint8	Reserved2[7];
	struct _vls_epctrs VLs[1];
};
typedef struct _STL_Error_Port_Counters_Rsp {
	uint64	PortSelectMask[4];				/* echo from request */
	uint32	VLSelectMask;					/* echo from request */
	uint32	Reserved;
	struct _port_epctrs Port[1];				/* actual array size defined by number of ports in attribute modifier */
} PACK_SUFFIX STLErrorPortCountersRsp, STL_ERROR_PORT_COUNTERS_RSP;


struct _port_error_info {
	uint8	PortNumber;
	uint8	Reserved[7];

	/* PortRcvErrorInfo */
	struct {
		struct { IB_BITFIELD3(uint8,
			Status : 1,
			Reserved : 3,
			ErrorCode : 4)
		} PACK_SUFFIX s;
		union {
			uint8	AsReg8[17];			/* 136 bits of error info */
			struct {
				uint8	PacketFlit1[8];	/* first 64 bits of flit 1 */
				uint8	PacketFlit2[8];	/* first 64 bits of flit 2 */
				struct { IB_BITFIELD3(uint8,
					Flit1Bits : 1,		/* bit 64 of flit 1 */
					Flit2Bits : 1,		/* bit 64 of flit 2 */
					Reserved : 6)
				} PACK_SUFFIX s;
			} PACK_SUFFIX EI1to12;		/* error info for codes 1-12 */
			struct {
				uint8	PacketBytes[8];	/* first 64 bits of VL Marker flit */
				struct { IB_BITFIELD2(uint8,
					FlitBits : 1,		/* bit 64 of VL Marker flit */
					Reserved : 7)
				} PACK_SUFFIX s;
			} PACK_SUFFIX EI13;			/* error info for code 13 */
		} ErrorInfo;
		uint8 Reserved[6];
	} PACK_SUFFIX PortRcvErrorInfo;

	/* ExcessiveBufferOverrunInfo */
	struct {
		struct { IB_BITFIELD3(uint8,
			Status : 1,
			SC : 5,
			Reserved : 2)
		} PACK_SUFFIX s;
		uint8 Reserved[7];
	} PACK_SUFFIX ExcessiveBufferOverrunInfo;

	/* PortXmitConstraintErrorInfo */
	struct {
		struct { IB_BITFIELD2(uint8,
			Status : 1,
			Reserved : 7)
		} PACK_SUFFIX s;
		uint8	Reserved;
		uint16	P_Key;
		STL_LID	SLID;
	} PACK_SUFFIX PortXmitConstraintErrorInfo;

	/* PortRcvConstraintErrorInfo */
	struct {
		struct { IB_BITFIELD3(uint8,
			Status : 1,
			Reserved : 3,
			ErrorCode: 4)
		} PACK_SUFFIX s;
		uint8	Reserved;
		uint16	P_Key;
		STL_LID	SLID;
	} PACK_SUFFIX PortRcvConstraintErrorInfo;

	/* PortRcvSwitchRelayErrorInfo */
	struct {
		struct { IB_BITFIELD3(uint8,
			Status : 1,
			RC : 3,
			ErrorCode : 4)
		} PACK_SUFFIX s;
		uint8 SLID_23_16;
		uint16 SLID_15_0;
		union {
			uint32	AsReg32;
			struct { IB_BITFIELD2(uint32,
				SC: 8,
				DLID: 24)
			} EI0; 						/* error code 0 */
			struct {
				uint8 EgressPortNum;
				uint8 DLID_23_16;
				uint16 DLID_15_0;
			} EI2; 						/* error code 2 */
			struct {
				uint8	EgressPortNum;
				uint8	SC;
				uint16	Reserved;
			} EI3; 						/* error code 3 */
		} ErrorInfo;
	} PACK_SUFFIX PortRcvSwitchRelayErrorInfo;

	/* UncorrectableErrorInfo */
	struct {
		struct { IB_BITFIELD3(uint8,
			Status : 1,
			Reserved : 3,
			ErrorCode : 4)
		} PACK_SUFFIX s;
		uint8	Reserved;
	} PACK_SUFFIX UncorrectableErrorInfo;

	/* FMConfigErrorInfo */
	struct {
		struct { IB_BITFIELD3(uint8,
			Status : 1,
			Reserved : 3,
			ErrorCode : 4)
		} PACK_SUFFIX s;
		union {
			uint8	AsReg8;
			struct {
				uint8	Distance;
			} EI0to2_8;					/* error code 0-2,8 */
			struct {
				uint8	VL;
			} EI3to5; 					/* error code 3-5 */
			struct {
				uint8	BadFlitBits;	/* bits [63:56] of bad packet */
			} EI6; 						/* error code 6 */
			struct {
				uint8	SC;
			} EI7; 						/* error code 7 */
		} ErrorInfo;
	} PACK_SUFFIX FMConfigErrorInfo;
	uint32	Reserved2;
} PACK_SUFFIX;

typedef union _STL_Error_Info_Mask {
	uint32 AsReg32;
	struct { IB_BITFIELD8(uint32,
		PortRcvErrorInfo : 1,
		ExcessiveBufferOverrunInfo : 1,
		PortXmitConstraintErrorInfo : 1,
		PortRcvConstraintErrorInfo : 1,
		PortRcvSwitchRelayErrorInfo : 1,
		UncorrectableErrorInfo : 1,
		FMConfigErrorInfo : 1,
		Reserved : 25)
	} PACK_SUFFIX s;
} PACK_SUFFIX STLErrorInfoMask_t;

typedef struct _STL_Error_Info_Req {
	uint64	PortSelectMask[4];				/* signifies for which ports the PMA is to respond */
	STLErrorInfoMask_t ErrorInfoSelectMask;
	uint32	Reserved;
} PACK_SUFFIX STLErrorInfoReq, STL_ERROR_INFO_REQ;

typedef struct _STL_Error_Info_Rsp {
	uint64	PortSelectMask[4];				/* signifies for which ports the PMA is to respond */
	STLErrorInfoMask_t ErrorInfoSelectMask;
	uint32	Reserved;
	struct _port_error_info Port[1]; /* x defined by number of ports in attribute modifier */
} PACK_SUFFIX STLErrorInfoRsp, STL_ERROR_INFO_RSP;

/* Attributes Structs Introduced in Gen2 */
typedef struct _STL2_Frequent_Counters_Req {
	uint64	PortSelectMask[4];
	uint32	VLSelectMask;
	union {
		uint32 AsReg32;
		struct { IB_BITFIELD3(uint32,
			Reserved : 24,
			LocalLinkIntegrityResolution : 4,
			LinkErrorRecoveryResolution : 4)
		} PACK_SUFFIX s;
	} res;
} PACK_SUFFIX STL2_FREQUENT_COUNTERS_REQ;

typedef struct _STL2_Frequent_Counters_Vl {
	uint64	PortVLXmitData;
	uint64	PortVLRcvData;
	uint64	PortVLXmitPkts;
	uint64	PortVLRcvPkts;
	uint64	PortVLXmitWait;
	uint64	PortVLXmitTimeCong;
	uint64	PortVLXmitWastedBW;
	uint64	PortVLXmitWaitData;
	uint64	PortVLRcvBubble;
} PACK_SUFFIX STL2_FREQUENT_COUNTERS_VL;

typedef struct _STL2_Frequent_Counters_Port {
	union {
		uint8 AsReg8;
		struct { IB_BITFIELD2(uint8,
			Reserved : 5,
			LinkQualityIndicator : 3)
		} PACK_SUFFIX s;
	} lq;
	uint8	Reserved[7];
	uint64	PortXmitData;
	uint64	PortRcvData;
	uint64	PortXmitPkts;
	uint64	PortRcvPkts;
	uint64	PortMulticastXmitPkts;
	uint64	PortMulticastRcvPkts;
	uint64	PortXmitReliableLTPs;
	uint64	PortRcvReliableLTPs;
	uint64	PortXmitWait;
	uint64	PortXmitTimeCong;
	uint64	PortXmitWastedBW;
	uint64	PortXmitWaitData;
	uint64	PortRcvBubble;
	uint64	InfrequentCounterSummary;
	STL2_FREQUENT_COUNTERS_VL VLs[1];
} PACK_SUFFIX STL2_FREQUENT_COUNTERS_PORT;

typedef struct _STL2_Frequent_Counters_Rsp {
	uint64	PortSelectMask[4];
	uint32	VLSelectMask;
	union {
		uint32 AsReg32;
		struct { IB_BITFIELD3(uint32,
			Reserved : 24,
			LocalLinkIntegrityResolution : 4,
			LinkErrorRecoveryResolution : 4)
		} PACK_SUFFIX s;
	} res;
	uint64	NodeClocks;
	STL2_FREQUENT_COUNTERS_PORT Ports[1];
} PACK_SUFFIX STL2_FREQUENT_COUNTERS_RSP;


typedef struct _STL2_Infrequent_Counters_Req {
	uint64	PortSelectMask[4];
	uint32	VLSelectMask;
	uint32	Reserved;
} PACK_SUFFIX STL2_INFREQUENT_COUNTERS_REQ;

typedef struct _STL2_Infrequent_Counters_Vl {
	uint64	PortVLXmitDiscards;
	uint64	SwPortVLCongestion;
	uint64	PortVLRcvFECN;
	uint64	PortVLRcvBECN;
	uint64	PortVLMarkFECN;
} PACK_SUFFIX STL2_INFREQUENT_COUNTERS_VL;

typedef struct _STL2_Infrequent_Counters_Port {
	uint64	PortRcvConstraintErrors;
	uint64	PortRcvSwitchRelayErrors;
	uint64	PortXmitDiscards;
	uint64	PortXmitConstraintErrors;
	uint64	PortRcvRemotePhysicalErrors;
	uint64	LocalLinkIntegrityErrors;
	uint64	PortRcvErrors;
	uint64	ExcessiveBufferOverruns;
	uint64	FMConfigErrors;
	uint64	SwPortCongestion;
	uint64	PortRcvFECN;
	uint64	PortRcvBECN;
	uint64	PortMarkFECN;
	uint32	LinkErrorRecovery;
	uint32	LinkDowned;
	uint8	UncorrectableErrors;
	uint8	Reserved2[7];
	STL2_INFREQUENT_COUNTERS_VL VLs[1];
} PACK_SUFFIX STL2_INFREQUENT_COUNTERS_PORT;

typedef struct _STL2_Infrequent_Counters_Rsp {
	uint64	PortSelectMask[4];
	uint32	VLSelectMask;
	uint32	Reserved;
	STL2_INFREQUENT_COUNTERS_PORT Ports[1];
} PACK_SUFFIX STL2_INFREQUENT_COUNTERS_RSP;


typedef struct _STL2_All_Counters_Req {
	uint8	PortNumber;
	uint8	Reserved[3];
	uint32	VLSelectMask;
} PACK_SUFFIX STL2_ALL_COUNTERS_REQ;

typedef struct _STL2_All_Counters_Vl {
	uint64	PortVLXmitData;
	uint64	PortVLRcvData;
	uint64	PortVLXmitPkts;
	uint64	PortVLRcvPkts;
	uint64	PortVLXmitWait;
	uint64	PortVLXmitTimeCong;
	uint64	PortVLXmitWastedBW;
	uint64	PortVLXmitWaitData;
	uint64	PortVLRcvBubble;

	uint64	PortVLXmitDiscards;
	uint64	SwPortVLCongestion;
	uint64	PortVLRcvFECN;
	uint64	PortVLRcvBECN;
	uint64	PortVLMarkFECN;
} PACK_SUFFIX STL2_ALL_COUNTERS_VL;

typedef struct _STL2_All_Counters_Rsp {
	uint8	PortNumber;
	uint8	Reserved[3];
	uint32	VLSelectMask;

	union {
		uint8 AsReg8;
		struct { IB_BITFIELD2(uint8,
			Reserved : 5,
			LinkQualityIndicator : 3)
		} PACK_SUFFIX s;
	} lq;
	uint8	Reserved2[7];
	uint64	NodeClocks;
	uint64	PortXmitData;
	uint64	PortRcvData;
	uint64	PortXmitPkts;
	uint64	PortRcvPkts;
	uint64	PortMulticastXmitPkts;
	uint64	PortMulticastRcvPkts;
	uint64	PortXmitReliableLTPs;
	uint64	PortRcvReliableLTPs;
	uint64	PortXmitWait;
	uint64	PortXmitTimeCong;
	uint64	PortXmitWastedBW;
	uint64	PortXmitWaitData;
	uint64	PortRcvBubble;

	uint64	PortRcvConstraintErrors;
	uint64	PortRcvSwitchRelayErrors;
	uint64	PortXmitDiscards;
	uint64	PortXmitConstraintErrors;
	uint64	PortRcvRemotePhysicalErrors;
	uint64	LocalLinkIntegrityErrors;
	uint64	PortRcvErrors;
	uint64	ExcessiveBufferOverruns;
	uint64	FMConfigErrors;
	uint64	SwPortCongestion;
	uint64	PortRcvFECN;
	uint64	PortRcvBECN;
	uint64	PortMarkFECN;
	uint32	LinkErrorRecovery;
	uint32	LinkDowned;
	uint8	UncorrectableErrors;
	uint8	Reserved3[7];

	STL2_ALL_COUNTERS_VL VLs[1];
} PACK_SUFFIX STL2_ALL_COUNTERS_RSP;

/* Swap routines */

static __inline
void
BSWAP_STL_PORT_STATUS_REQ(STL_PORT_STATUS_REQ *Dest)
{
#if CPU_LE
	Dest->VLSelectMask = ntoh32(Dest->VLSelectMask);
#endif
}

static __inline
void
BSWAP_STL_PORT_STATUS_RSP(STL_PORT_STATUS_RSP *Dest)
{
#if CPU_LE
	int i;
	uint32 VLSelectMask;

	Dest->VLSelectMask =  VLSelectMask 	= ntoh32(Dest->VLSelectMask);
	Dest->PortXmitData 					= ntoh64(Dest->PortXmitData);
	Dest->PortRcvData 					= ntoh64(Dest->PortRcvData);
	Dest->PortXmitPkts 					= ntoh64(Dest->PortXmitPkts);
	Dest->PortRcvPkts 					= ntoh64(Dest->PortRcvPkts);
	Dest->PortMulticastXmitPkts 		= ntoh64(Dest->PortMulticastXmitPkts);
	Dest->PortMulticastRcvPkts 			= ntoh64(Dest->PortMulticastRcvPkts);
	Dest->PortXmitWait 					= ntoh64(Dest->PortXmitWait);
	Dest->SwPortCongestion 				= ntoh64(Dest->SwPortCongestion);
	Dest->PortRcvFECN 					= ntoh64(Dest->PortRcvFECN);
	Dest->PortRcvBECN 					= ntoh64(Dest->PortRcvBECN);
	Dest->PortXmitTimeCong 				= ntoh64(Dest->PortXmitTimeCong);
	Dest->PortXmitWastedBW 				= ntoh64(Dest->PortXmitWastedBW);
	Dest->PortXmitWaitData 				= ntoh64(Dest->PortXmitWaitData);
	Dest->PortRcvBubble 				= ntoh64(Dest->PortRcvBubble);
	Dest->PortMarkFECN 					= ntoh64(Dest->PortMarkFECN);
	Dest->PortRcvConstraintErrors 		= ntoh64(Dest->PortRcvConstraintErrors);
	Dest->PortRcvSwitchRelayErrors 		= ntoh64(Dest->PortRcvSwitchRelayErrors);
	Dest->PortXmitDiscards 				= ntoh64(Dest->PortXmitDiscards);
	Dest->PortXmitConstraintErrors 		= ntoh64(Dest->PortXmitConstraintErrors);
	Dest->PortRcvRemotePhysicalErrors 	= ntoh64(Dest->PortRcvRemotePhysicalErrors);
	Dest->LocalLinkIntegrityErrors 		= ntoh64(Dest->LocalLinkIntegrityErrors);
	Dest->PortRcvErrors 				= ntoh64(Dest->PortRcvErrors);
	Dest->ExcessiveBufferOverruns 		= ntoh64(Dest->ExcessiveBufferOverruns);
	Dest->FMConfigErrors 				= ntoh64(Dest->FMConfigErrors);
	Dest->LinkErrorRecovery 			= ntoh32(Dest->LinkErrorRecovery);
	Dest->LinkDowned 					= ntoh32(Dest->LinkDowned);
	/* Count the bits in the mask and process the VLs in succession */
	/* Assume that even though VL numbers may not be contiguous, that entries */
	/*   in the array are */
	for (i = 0; VLSelectMask && i < 32; VLSelectMask >>= (uint32)1) {
		if (VLSelectMask & (uint32)1) {
			Dest->VLs[i].PortVLXmitData 	= ntoh64(Dest->VLs[i].PortVLXmitData);
			Dest->VLs[i].PortVLRcvData 		= ntoh64(Dest->VLs[i].PortVLRcvData);
			Dest->VLs[i].PortVLXmitPkts 	= ntoh64(Dest->VLs[i].PortVLXmitPkts);
			Dest->VLs[i].PortVLRcvPkts 		= ntoh64(Dest->VLs[i].PortVLRcvPkts);
			Dest->VLs[i].PortVLXmitWait 	= ntoh64(Dest->VLs[i].PortVLXmitWait);
			Dest->VLs[i].SwPortVLCongestion = ntoh64(Dest->VLs[i].SwPortVLCongestion);
			Dest->VLs[i].PortVLRcvFECN 		= ntoh64(Dest->VLs[i].PortVLRcvFECN);
			Dest->VLs[i].PortVLRcvBECN 		= ntoh64(Dest->VLs[i].PortVLRcvBECN);
			Dest->VLs[i].PortVLXmitTimeCong = ntoh64(Dest->VLs[i].PortVLXmitTimeCong);
			Dest->VLs[i].PortVLXmitWastedBW = ntoh64(Dest->VLs[i].PortVLXmitWastedBW);
			Dest->VLs[i].PortVLXmitWaitData = ntoh64(Dest->VLs[i].PortVLXmitWaitData);
			Dest->VLs[i].PortVLRcvBubble 	= ntoh64(Dest->VLs[i].PortVLRcvBubble);
			Dest->VLs[i].PortVLMarkFECN 	= ntoh64(Dest->VLs[i].PortVLMarkFECN);
			Dest->VLs[i].PortVLXmitDiscards = ntoh64(Dest->VLs[i].PortVLXmitDiscards);
			i++;
		}
	}
#endif
}

static __inline void
BSWAP_STL_VPORT_COUNTERS(STL_VPORT_COUNTERS *Dest)
{
#if CPU_LE
	Dest->Reserved				= ntoh16(Dest->Reserved);
	Dest->CounterSelect			= ntoh16(Dest->CounterSelect);
	Dest->PortXmitData			= ntoh64(Dest->PortXmitData);
	Dest->PortRcvData				= ntoh64(Dest->PortRcvData);
	Dest->PortXmitPkts			= ntoh64(Dest->PortXmitPkts);
	Dest->PortRcvPkts				= ntoh64(Dest->PortRcvPkts);
	Dest->PortUnicastXmitPkts	= ntoh64(Dest->PortUnicastXmitPkts);
	Dest->PortUnicastRcvPkts	= ntoh64(Dest->PortUnicastRcvPkts);
	Dest->PortMultiCastXmitPkts	= ntoh64(Dest->PortMultiCastXmitPkts);
	Dest->PortMultiCastRcvPkts	= ntoh64(Dest->PortMultiCastRcvPkts);
	Dest->PortRelayErrors			= ntoh64(Dest->PortRelayErrors);
#endif
}

static __inline void
BSWAP_STL_CLEAR_PORT_STATUS_REQ(STL_CLEAR_PORT_STATUS *Dest)
{
#if CPU_LE
	int i;
	for (i = 0; i < 4; i++)
		Dest->PortSelectMask[i] = ntoh64(Dest->PortSelectMask[i]);
	Dest->CounterSelectMask.AsReg32 = ntoh32(Dest->CounterSelectMask.AsReg32);
#endif
}

static __inline void
BSWAP_STL_DATA_PORT_COUNTERS_REQ(STL_DATA_PORT_COUNTERS_REQ *Dest)
{
#if CPU_LE
	int i;
	for (i = 0; i < 4; i++)
		Dest->PortSelectMask[i] = ntoh64(Dest->PortSelectMask[i]);
	Dest->VLSelectMask = ntoh32(Dest->VLSelectMask);
	Dest->res.AsReg32 = ntoh32(Dest->res.AsReg32);
#endif
}

static __inline void
BSWAP_STL_DATA_PORT_COUNTERS_RSP(STL_DATA_PORT_COUNTERS_RSP *Dest)
{
#if CPU_LE
	int i, j;
	uint8  PortCount = 0;
	uint8  VlCount = 0;
	uint64 PortSelectMask;
	uint32 VLSelectMask;
	struct _port_dpctrs *dPort;

	for (i = 0; i < 4; i++) {
		PortSelectMask = Dest->PortSelectMask[3-i] = ntoh64(Dest->PortSelectMask[3-i]);
		for (j = 0; PortSelectMask && j < 64; j++, PortSelectMask >>= (uint64)1) {
			if (PortSelectMask & (uint64)1) PortCount++;
		}
	}
	VLSelectMask = Dest->VLSelectMask = ntoh32(Dest->VLSelectMask);
	for (i = 0; VLSelectMask && i < 32; i++, VLSelectMask >>= (uint32)1) {
		if (VLSelectMask & (uint32)1) VlCount++;
	}
	Dest->res.AsReg32 = ntoh32(Dest->res.AsReg32);

	dPort = &Dest->Port[0];
	for (i = 0; i < PortCount; i++) {
		dPort->lq.AsReg32 				= ntoh32(dPort->lq.AsReg32);
		dPort->PortXmitData 			= ntoh64(dPort->PortXmitData);
		dPort->PortRcvData 				= ntoh64(dPort->PortRcvData);
		dPort->PortXmitPkts 			= ntoh64(dPort->PortXmitPkts);
		dPort->PortRcvPkts 				= ntoh64(dPort->PortRcvPkts);
		dPort->PortMulticastXmitPkts 	= ntoh64(dPort->PortMulticastXmitPkts);
		dPort->PortMulticastRcvPkts 	= ntoh64(dPort->PortMulticastRcvPkts);
		dPort->PortXmitWait 			= ntoh64(dPort->PortXmitWait);
		dPort->SwPortCongestion 		= ntoh64(dPort->SwPortCongestion);
		dPort->PortRcvFECN 				= ntoh64(dPort->PortRcvFECN);
		dPort->PortRcvBECN 				= ntoh64(dPort->PortRcvBECN);
		dPort->PortXmitTimeCong 		= ntoh64(dPort->PortXmitTimeCong);
		dPort->PortXmitWastedBW 		= ntoh64(dPort->PortXmitWastedBW);
		dPort->PortXmitWaitData 		= ntoh64(dPort->PortXmitWaitData);
		dPort->PortRcvBubble 			= ntoh64(dPort->PortRcvBubble);
		dPort->PortMarkFECN 			= ntoh64(dPort->PortMarkFECN);
		dPort->PortErrorCounterSummary 	= ntoh64(dPort->PortErrorCounterSummary);
		for (j = 0; j < VlCount; j++) {
			dPort->VLs[j].PortVLXmitData 		= ntoh64(dPort->VLs[j].PortVLXmitData);
			dPort->VLs[j].PortVLRcvData 		= ntoh64(dPort->VLs[j].PortVLRcvData);
			dPort->VLs[j].PortVLXmitPkts 		= ntoh64(dPort->VLs[j].PortVLXmitPkts);
			dPort->VLs[j].PortVLRcvPkts 		= ntoh64(dPort->VLs[j].PortVLRcvPkts);
			dPort->VLs[j].PortVLXmitWait 		= ntoh64(dPort->VLs[j].PortVLXmitWait);
			dPort->VLs[j].SwPortVLCongestion 	= ntoh64(dPort->VLs[j].SwPortVLCongestion);
			dPort->VLs[j].PortVLRcvFECN 		= ntoh64(dPort->VLs[j].PortVLRcvFECN);
			dPort->VLs[j].PortVLRcvBECN 		= ntoh64(dPort->VLs[j].PortVLRcvBECN);
			dPort->VLs[j].PortVLXmitTimeCong 	= ntoh64(dPort->VLs[j].PortVLXmitTimeCong);
			dPort->VLs[j].PortVLXmitWastedBW 	= ntoh64(dPort->VLs[j].PortVLXmitWastedBW);
			dPort->VLs[j].PortVLXmitWaitData 	= ntoh64(dPort->VLs[j].PortVLXmitWaitData);
			dPort->VLs[j].PortVLRcvBubble 		= ntoh64(dPort->VLs[j].PortVLRcvBubble);
			dPort->VLs[j].PortVLMarkFECN 		= ntoh64(dPort->VLs[j].PortVLMarkFECN);
		}
		dPort = (struct _port_dpctrs *)&dPort->VLs[VlCount];
	}
#endif
}

static __inline void
BSWAP_STL_ERROR_PORT_COUNTERS_REQ(STL_ERROR_PORT_COUNTERS_REQ *Dest)
{
#if CPU_LE
	int i;
	for (i = 0; i < 4; i++)
		Dest->PortSelectMask[i] = ntoh64(Dest->PortSelectMask[i]);
	Dest->VLSelectMask = ntoh32(Dest->VLSelectMask);
#endif
}

static __inline void
BSWAP_STL_ERROR_PORT_COUNTERS_RSP(STL_ERROR_PORT_COUNTERS_RSP *Dest)
{
#if CPU_LE
	int i, j;
	uint8  PortCount = 0;
	uint8  VlCount = 0;
	uint64 PortSelectMask;
	uint32 VLSelectMask;
	struct _port_epctrs *ePort;

	for (i = 0; i < 4; i++) {
		PortSelectMask = Dest->PortSelectMask[3-i] = ntoh64(Dest->PortSelectMask[3-i]);
		for (j = 0; PortSelectMask && j < 64; j++, PortSelectMask >>= (uint64)1) {
			if (PortSelectMask & (uint64)1) PortCount++;
		}
	}
	VLSelectMask = Dest->VLSelectMask = ntoh32(Dest->VLSelectMask);
	for (i = 0; VLSelectMask && i < 32; i++, VLSelectMask >>= (uint32)1) {
		if (VLSelectMask & (uint32)1) VlCount++;
	}

	ePort = &Dest->Port[0];
	for (i = 0; i < PortCount; i++) {
		ePort->PortRcvConstraintErrors 		= ntoh64(ePort->PortRcvConstraintErrors);
		ePort->PortRcvSwitchRelayErrors 	= ntoh64(ePort->PortRcvSwitchRelayErrors);
		ePort->PortXmitDiscards 			= ntoh64(ePort->PortXmitDiscards);
		ePort->PortXmitConstraintErrors 	= ntoh64(ePort->PortXmitConstraintErrors);
		ePort->PortRcvRemotePhysicalErrors 	= ntoh64(ePort->PortRcvRemotePhysicalErrors);
		ePort->LocalLinkIntegrityErrors 	= ntoh64(ePort->LocalLinkIntegrityErrors);
		ePort->PortRcvErrors 				= ntoh64(ePort->PortRcvErrors);
		ePort->ExcessiveBufferOverruns 		= ntoh64(ePort->ExcessiveBufferOverruns);
		ePort->FMConfigErrors 				= ntoh64(ePort->FMConfigErrors);
		ePort->LinkErrorRecovery 			= ntoh32(ePort->LinkErrorRecovery);
		ePort->LinkDowned 					= ntoh32(ePort->LinkDowned);

		for (j = 0; j < VlCount; j++) {
			ePort->VLs[j].PortVLXmitDiscards = ntoh64(ePort->VLs[j].PortVLXmitDiscards);
		}
		ePort = (struct _port_epctrs *)(&ePort->VLs[VlCount]);
	}
#endif
}

static __inline void
BSWAP_STL_ERROR_INFO_REQ(STL_ERROR_INFO_REQ *Dest)
{
#if CPU_LE
	int i;

	for (i = 0; i < 4; i++) {
		Dest->PortSelectMask[3-i] = ntoh64(Dest->PortSelectMask[3-i]);
	}
	Dest->ErrorInfoSelectMask.AsReg32 = ntoh32(Dest->ErrorInfoSelectMask.AsReg32);
#endif
}

static __inline void
BSWAP_STL_ERROR_INFO_RSP(STL_ERROR_INFO_RSP *Dest)
{
#if CPU_LE
	int i, j;
	uint8  PortCount = 0;
	uint64 PortSelectMask;

	for (i = 0; i < 4; i++) {
		PortSelectMask = Dest->PortSelectMask[3-i] = ntoh64(Dest->PortSelectMask[3-i]);
		for (j = 0; PortSelectMask && j < 64; j++, PortSelectMask >>= (uint64)1) {
			if (PortSelectMask & (uint64)1) PortCount++;
		}
	}
	for (i = 0; i < PortCount; i++) {
		Dest->Port[i].PortXmitConstraintErrorInfo.P_Key = ntoh16(Dest->Port[i].PortXmitConstraintErrorInfo.P_Key);
		Dest->Port[i].PortXmitConstraintErrorInfo.SLID 	= ntoh32(Dest->Port[i].PortXmitConstraintErrorInfo.SLID);
		Dest->Port[i].PortRcvConstraintErrorInfo.P_Key 	= ntoh16(Dest->Port[i].PortRcvConstraintErrorInfo.P_Key);
		Dest->Port[i].PortRcvConstraintErrorInfo.SLID 	= ntoh32(Dest->Port[i].PortRcvConstraintErrorInfo.SLID);

		Dest->Port[i].PortRcvSwitchRelayErrorInfo.SLID_15_0 = ntoh16(Dest->Port[i].PortRcvSwitchRelayErrorInfo.SLID_15_0);
		if (Dest->Port[i].PortRcvSwitchRelayErrorInfo.s.ErrorCode == 0) {
			Dest->Port[i].PortRcvSwitchRelayErrorInfo.ErrorInfo.AsReg32 = ntoh32(Dest->Port[i].PortRcvSwitchRelayErrorInfo.ErrorInfo.AsReg32);
		} else if (Dest->Port[i].PortRcvSwitchRelayErrorInfo.s.ErrorCode == 2) {
			Dest->Port[i].PortRcvSwitchRelayErrorInfo.ErrorInfo.EI2.DLID_15_0 = ntoh16(Dest->Port[i].PortRcvSwitchRelayErrorInfo.ErrorInfo.EI2.DLID_15_0);
		}
	}
	Dest->ErrorInfoSelectMask.AsReg32 = ntoh32(Dest->ErrorInfoSelectMask.AsReg32);
#endif
}

static __inline
void
BSWAP_STL2_FREQUENT_COUNTERS_REQ(STL2_FREQUENT_COUNTERS_REQ *Dest)
{
#if CPU_LE
	int i;
	for (i = 0; i < 4; i++)
		Dest->PortSelectMask[i] = ntoh64(Dest->PortSelectMask[i]);
	Dest->VLSelectMask = ntoh32(Dest->VLSelectMask);
	Dest->res.AsReg32 = ntoh32(Dest->res.AsReg32);
#endif
}

static __inline
void
BSWAP_STL2_FREQUENT_COUNTERS_RSP(STL2_FREQUENT_COUNTERS_RSP *Dest)
{
#if CPU_LE
	int i, j;
	uint8  PortCount = 0;
	uint8  VlCount = 0;
	uint64 PortSelectMask;
	uint32 VLSelectMask;
	STL2_FREQUENT_COUNTERS_PORT *dPort;

	for (i = 0; i < 4; i++) {
		PortSelectMask = Dest->PortSelectMask[3-i] = ntoh64(Dest->PortSelectMask[3-i]);
		for (j = 0; PortSelectMask && j < 64; j++, PortSelectMask >>= (uint64)1) {
			if (PortSelectMask & (uint64)1) PortCount++;
		}
	}
	VLSelectMask = Dest->VLSelectMask = ntoh32(Dest->VLSelectMask);
	for (i = 0; VLSelectMask && i < 32; i++, VLSelectMask >>= (uint32)1) {
		if (VLSelectMask & (uint32)1) VlCount++;
	}
	Dest->res.AsReg32	= ntoh32(Dest->res.AsReg32);
	Dest->NodeClocks 	= ntoh64(Dest->NodeClocks);

	dPort = &Dest->Ports[0];
	for (i = 0; i < PortCount; i++) {
		dPort->PortXmitData 			= ntoh64(dPort->PortXmitData);
		dPort->PortRcvData 				= ntoh64(dPort->PortRcvData);
		dPort->PortXmitPkts 			= ntoh64(dPort->PortXmitPkts);
		dPort->PortRcvPkts 				= ntoh64(dPort->PortRcvPkts);
		dPort->PortMulticastXmitPkts 	= ntoh64(dPort->PortMulticastXmitPkts);
		dPort->PortMulticastRcvPkts 	= ntoh64(dPort->PortMulticastRcvPkts);
		dPort->PortXmitReliableLTPs 	= ntoh64(dPort->PortXmitReliableLTPs);
		dPort->PortRcvReliableLTPs		= ntoh64(dPort->PortRcvReliableLTPs);
		dPort->PortXmitWait 			= ntoh64(dPort->PortXmitWait);
		dPort->PortXmitTimeCong 		= ntoh64(dPort->PortXmitTimeCong);
		dPort->PortXmitWastedBW 		= ntoh64(dPort->PortXmitWastedBW);
		dPort->PortXmitWaitData 		= ntoh64(dPort->PortXmitWaitData);
		dPort->PortRcvBubble 			= ntoh64(dPort->PortRcvBubble);
		dPort->InfrequentCounterSummary = ntoh64(dPort->InfrequentCounterSummary);
		for (j = 0; j < VlCount; j++) {
			dPort->VLs[j].PortVLXmitData 		= ntoh64(dPort->VLs[j].PortVLXmitData);
			dPort->VLs[j].PortVLRcvData 		= ntoh64(dPort->VLs[j].PortVLRcvData);
			dPort->VLs[j].PortVLXmitPkts 		= ntoh64(dPort->VLs[j].PortVLXmitPkts);
			dPort->VLs[j].PortVLRcvPkts 		= ntoh64(dPort->VLs[j].PortVLRcvPkts);
			dPort->VLs[j].PortVLXmitWait 		= ntoh64(dPort->VLs[j].PortVLXmitWait);
			dPort->VLs[j].PortVLXmitTimeCong 	= ntoh64(dPort->VLs[j].PortVLXmitTimeCong);
			dPort->VLs[j].PortVLXmitWastedBW 	= ntoh64(dPort->VLs[j].PortVLXmitWastedBW);
			dPort->VLs[j].PortVLXmitWaitData 	= ntoh64(dPort->VLs[j].PortVLXmitWaitData);
			dPort->VLs[j].PortVLRcvBubble 		= ntoh64(dPort->VLs[j].PortVLRcvBubble);
		}
		dPort = (STL2_FREQUENT_COUNTERS_PORT *)&dPort->VLs[VlCount];
	}
#endif
}


static __inline
void
BSWAP_STL2_INFREQUENT_COUNTERS_REQ(STL2_INFREQUENT_COUNTERS_REQ *Dest)
{
#if CPU_LE
	int i;
	for (i = 0; i < 4; i++)
		Dest->PortSelectMask[i] = ntoh64(Dest->PortSelectMask[i]);
	Dest->VLSelectMask = ntoh32(Dest->VLSelectMask);
#endif
}

static __inline
void
BSWAP_STL2_INFREQUENT_COUNTERS_RSP(STL2_INFREQUENT_COUNTERS_RSP *Dest)
{
#if CPU_LE
	int i, j;
	uint8  PortCount = 0;
	uint8  VlCount = 0;
	uint64 PortSelectMask;
	uint32 VLSelectMask;
	STL2_INFREQUENT_COUNTERS_PORT *dPort;

	for (i = 0; i < 4; i++) {
		PortSelectMask = Dest->PortSelectMask[3-i] = ntoh64(Dest->PortSelectMask[3-i]);
		for (j = 0; PortSelectMask && j < 64; j++, PortSelectMask >>= (uint64)1) {
			if (PortSelectMask & (uint64)1) PortCount++;
		}
	}
	VLSelectMask = Dest->VLSelectMask = ntoh32(Dest->VLSelectMask);
	for (i = 0; VLSelectMask && i < 32; i++, VLSelectMask >>= (uint32)1) {
		if (VLSelectMask & (uint32)1) VlCount++;
	}

	dPort = &Dest->Ports[0];
	for (i = 0; i < PortCount; i++) {
		dPort->PortRcvConstraintErrors 		= ntoh64(dPort->PortRcvConstraintErrors);
		dPort->PortRcvSwitchRelayErrors 	= ntoh64(dPort->PortRcvSwitchRelayErrors);
		dPort->PortXmitDiscards 			= ntoh64(dPort->PortXmitDiscards);
		dPort->PortXmitConstraintErrors 	= ntoh64(dPort->PortXmitConstraintErrors);
		dPort->PortRcvRemotePhysicalErrors 	= ntoh64(dPort->PortRcvRemotePhysicalErrors);
		dPort->LocalLinkIntegrityErrors 	= ntoh64(dPort->LocalLinkIntegrityErrors);
		dPort->PortRcvErrors 				= ntoh64(dPort->PortRcvErrors);
		dPort->ExcessiveBufferOverruns		= ntoh64(dPort->ExcessiveBufferOverruns);
		dPort->FMConfigErrors 				= ntoh64(dPort->FMConfigErrors);
		dPort->SwPortCongestion 			= ntoh64(dPort->SwPortCongestion);
		dPort->PortRcvFECN 					= ntoh64(dPort->PortRcvFECN);
		dPort->PortRcvBECN 					= ntoh64(dPort->PortRcvBECN);
		dPort->PortMarkFECN 				= ntoh64(dPort->PortMarkFECN);
		dPort->LinkErrorRecovery 			= ntoh32(dPort->LinkErrorRecovery);
		dPort->LinkDowned 					= ntoh32(dPort->LinkDowned);
		for (j = 0; j < VlCount; j++) {
			dPort->VLs[j].PortVLXmitDiscards 	= ntoh64(dPort->VLs[j].PortVLXmitDiscards);
			dPort->VLs[j].SwPortVLCongestion 	= ntoh64(dPort->VLs[j].SwPortVLCongestion);
			dPort->VLs[j].PortVLRcvFECN 		= ntoh64(dPort->VLs[j].PortVLRcvFECN);
			dPort->VLs[j].PortVLRcvBECN 		= ntoh64(dPort->VLs[j].PortVLRcvBECN);
			dPort->VLs[j].PortVLMarkFECN 		= ntoh64(dPort->VLs[j].PortVLMarkFECN);
		}
		dPort = (STL2_INFREQUENT_COUNTERS_PORT *)&dPort->VLs[VlCount];
	}
#endif
}


static __inline
void
BSWAP_STL2_ALL_COUNTERS_REQ(STL2_ALL_COUNTERS_REQ *Dest)
{
#if CPU_LE
	Dest->VLSelectMask = ntoh32(Dest->VLSelectMask);
#endif
}

static __inline
void
BSWAP_STL2_ALL_COUNTERS_RSP(STL2_ALL_COUNTERS_RSP *Dest)
{
#if CPU_LE
	int i;
	uint8  VlCount = 0;
	uint32 VLSelectMask;

	VLSelectMask = Dest->VLSelectMask = ntoh32(Dest->VLSelectMask);
	for (i = 0; VLSelectMask && i < 32; i++, VLSelectMask >>= (uint32)1) {
		if (VLSelectMask & (uint32)1) VlCount++;
	}
	Dest->NodeClocks 					= ntoh64(Dest->NodeClocks);
	Dest->PortXmitData 					= ntoh64(Dest->PortXmitData);
	Dest->PortRcvData 					= ntoh64(Dest->PortRcvData);
	Dest->PortXmitPkts 					= ntoh64(Dest->PortXmitPkts);
	Dest->PortRcvPkts 					= ntoh64(Dest->PortRcvPkts);
	Dest->PortMulticastXmitPkts 		= ntoh64(Dest->PortMulticastXmitPkts);
	Dest->PortMulticastRcvPkts 			= ntoh64(Dest->PortMulticastRcvPkts);
	Dest->PortXmitReliableLTPs 			= ntoh64(Dest->PortXmitReliableLTPs);
	Dest->PortRcvReliableLTPs			= ntoh64(Dest->PortRcvReliableLTPs);
	Dest->PortXmitWait 					= ntoh64(Dest->PortXmitWait);
	Dest->PortXmitTimeCong 				= ntoh64(Dest->PortXmitTimeCong);
	Dest->PortXmitWastedBW 				= ntoh64(Dest->PortXmitWastedBW);
	Dest->PortXmitWaitData 				= ntoh64(Dest->PortXmitWaitData);
	Dest->PortRcvBubble 				= ntoh64(Dest->PortRcvBubble);
	Dest->PortRcvConstraintErrors 		= ntoh64(Dest->PortRcvConstraintErrors);
	Dest->PortRcvSwitchRelayErrors 		= ntoh64(Dest->PortRcvSwitchRelayErrors);
	Dest->PortXmitDiscards 				= ntoh64(Dest->PortXmitDiscards);
	Dest->PortXmitConstraintErrors 		= ntoh64(Dest->PortXmitConstraintErrors);
	Dest->PortRcvRemotePhysicalErrors	= ntoh64(Dest->PortRcvRemotePhysicalErrors);
	Dest->LocalLinkIntegrityErrors		= ntoh64(Dest->LocalLinkIntegrityErrors);
	Dest->PortRcvErrors 				= ntoh64(Dest->PortRcvErrors);
	Dest->ExcessiveBufferOverruns		= ntoh64(Dest->ExcessiveBufferOverruns);
	Dest->FMConfigErrors 				= ntoh64(Dest->FMConfigErrors);
	Dest->SwPortCongestion 				= ntoh64(Dest->SwPortCongestion);
	Dest->PortRcvFECN 					= ntoh64(Dest->PortRcvFECN);
	Dest->PortRcvBECN 					= ntoh64(Dest->PortRcvBECN);
	Dest->PortMarkFECN 					= ntoh64(Dest->PortMarkFECN);
	Dest->LinkErrorRecovery 			= ntoh32(Dest->LinkErrorRecovery);
	Dest->LinkDowned 					= ntoh32(Dest->LinkDowned);
	for (i = 0; i < VlCount; i++) {
		Dest->VLs[i].PortVLXmitData 	= ntoh64(Dest->VLs[i].PortVLXmitData);
		Dest->VLs[i].PortVLRcvData 		= ntoh64(Dest->VLs[i].PortVLRcvData);
		Dest->VLs[i].PortVLXmitPkts 	= ntoh64(Dest->VLs[i].PortVLXmitPkts);
		Dest->VLs[i].PortVLRcvPkts 		= ntoh64(Dest->VLs[i].PortVLRcvPkts);
		Dest->VLs[i].PortVLXmitWait 	= ntoh64(Dest->VLs[i].PortVLXmitWait);
		Dest->VLs[i].PortVLXmitTimeCong = ntoh64(Dest->VLs[i].PortVLXmitTimeCong);
		Dest->VLs[i].PortVLXmitWastedBW = ntoh64(Dest->VLs[i].PortVLXmitWastedBW);
		Dest->VLs[i].PortVLXmitWaitData = ntoh64(Dest->VLs[i].PortVLXmitWaitData);
		Dest->VLs[i].PortVLRcvBubble 	= ntoh64(Dest->VLs[i].PortVLRcvBubble);
		Dest->VLs[i].PortVLXmitDiscards = ntoh64(Dest->VLs[i].PortVLXmitDiscards);
		Dest->VLs[i].SwPortVLCongestion = ntoh64(Dest->VLs[i].SwPortVLCongestion);
		Dest->VLs[i].PortVLRcvFECN 		= ntoh64(Dest->VLs[i].PortVLRcvFECN);
		Dest->VLs[i].PortVLRcvBECN 		= ntoh64(Dest->VLs[i].PortVLRcvBECN);
		Dest->VLs[i].PortVLMarkFECN 	= ntoh64(Dest->VLs[i].PortVLMarkFECN);
	}
#endif
}


/**
 * Copy data in a STL_PORT_STATUS_RSP variable into a STL_PORT_COUNTERS_DATA variable
 *
 * @param SrcPortStatus - pointer to STL_PORT_STATUS_RSP variable from which to copy
 * @param DestPortCounters - pointer to STL_PORT_COUNTERS_DATA variable to copy to
 * @param portInfo - optional pointer to STL_PORT_INFO variable to gather numLanesDown from
 *
 */
static __inline void StlPortStatusToPortCounters(STL_PORT_STATUS_RSP *SrcPortStatus, STL_PORT_COUNTERS_DATA *DestPortCounters, STL_PORT_INFO *portInfo)
{
	DestPortCounters->linkErrorRecovery           = SrcPortStatus->LinkErrorRecovery;
	DestPortCounters->linkDowned                  = SrcPortStatus->LinkDowned;
	DestPortCounters->portRcvErrors               = SrcPortStatus->PortRcvErrors;
	DestPortCounters->portRcvRemotePhysicalErrors = SrcPortStatus->PortRcvRemotePhysicalErrors;
	DestPortCounters->portRcvSwitchRelayErrors    = SrcPortStatus->PortRcvSwitchRelayErrors;
	DestPortCounters->portXmitDiscards            = SrcPortStatus->PortXmitDiscards;
	DestPortCounters->portXmitConstraintErrors    = SrcPortStatus->PortXmitConstraintErrors;
	DestPortCounters->portRcvConstraintErrors     = SrcPortStatus->PortRcvConstraintErrors;
	DestPortCounters->localLinkIntegrityErrors    = SrcPortStatus->LocalLinkIntegrityErrors;
	DestPortCounters->excessiveBufferOverruns     = SrcPortStatus->ExcessiveBufferOverruns;
	DestPortCounters->portXmitData                = SrcPortStatus->PortXmitData;
	DestPortCounters->portRcvData                 = SrcPortStatus->PortRcvData;
	DestPortCounters->portXmitPkts                = SrcPortStatus->PortXmitPkts;
	DestPortCounters->portRcvPkts                 = SrcPortStatus->PortRcvPkts;
	DestPortCounters->portMulticastXmitPkts       = SrcPortStatus->PortMulticastXmitPkts;
	DestPortCounters->portMulticastRcvPkts        = SrcPortStatus->PortMulticastRcvPkts;
	DestPortCounters->portXmitWait                = SrcPortStatus->PortXmitWait;
	DestPortCounters->swPortCongestion            = SrcPortStatus->SwPortCongestion;
	DestPortCounters->portRcvFECN                 = SrcPortStatus->PortRcvFECN;
	DestPortCounters->portRcvBECN                 = SrcPortStatus->PortRcvBECN;
	DestPortCounters->portXmitTimeCong            = SrcPortStatus->PortXmitTimeCong;
	DestPortCounters->portXmitWastedBW            = SrcPortStatus->PortXmitWastedBW;
	DestPortCounters->portXmitWaitData            = SrcPortStatus->PortXmitWaitData;
	DestPortCounters->portRcvBubble               = SrcPortStatus->PortRcvBubble;
	DestPortCounters->portMarkFECN                = SrcPortStatus->PortMarkFECN;
	DestPortCounters->fmConfigErrors              = SrcPortStatus->FMConfigErrors;
	DestPortCounters->uncorrectableErrors         = SrcPortStatus->UncorrectableErrors;
	DestPortCounters->lq.s.linkQualityIndicator   = SrcPortStatus->lq.s.LinkQualityIndicator;
	if (portInfo) {
		DestPortCounters->lq.s.numLanesDown = StlGetNumLanesDown(portInfo);
	}
}
/**
 * Copy data in a STL_PORT_COUNTERS_DATA variable into a STL2_PORT_COUNTERS_G2
 * variable
 *
 * @param portCounters   - pointer to STL_PORT_COUNTERS_DATA variable from which to copy
 * @param portCountersG2 - pointer to STL2_PORT_COUNTERS_G2 variable to copy to
 *
 */
static __inline void StlPortCountersToPortCountersG2(STL_PORT_COUNTERS_DATA *portCounters, STL2_PORT_COUNTERS_G2 *portCountersG2)
{
	portCountersG2->nodeLid                      = portCounters->nodeLid;
	portCountersG2->portNumber                   = portCounters->portNumber;
	portCountersG2->flags                        = portCounters->flags;
	portCountersG2->imageId                      = portCounters->imageId;
	portCountersG2->nodeClocks                   = 0;
	portCountersG2->portXmitData                 = portCounters->portXmitData;
	portCountersG2->portRcvData                  = portCounters->portRcvData;
	portCountersG2->portXmitPkts                 = portCounters->portXmitPkts;
	portCountersG2->portRcvPkts                  = portCounters->portRcvPkts;
	portCountersG2->portMulticastXmitPkts        = portCounters->portMulticastXmitPkts;
	portCountersG2->portMulticastRcvPkts         = portCounters->portMulticastRcvPkts;
	portCountersG2->portXmitReliableLTPs         = 0;
	portCountersG2->portRcvReliableLTPs          = 0;
	portCountersG2->localLinkIntegrityErrors     = portCounters->localLinkIntegrityErrors;
	portCountersG2->fmConfigErrors               = portCounters->fmConfigErrors;
	portCountersG2->portRcvErrors                = portCounters->portRcvErrors;
	portCountersG2->excessiveBufferOverruns      = portCounters->excessiveBufferOverruns;
	portCountersG2->portRcvConstraintErrors      = portCounters->portRcvConstraintErrors;
	portCountersG2->portRcvSwitchRelayErrors     = portCounters->portRcvSwitchRelayErrors;
	portCountersG2->portXmitDiscards             = portCounters->portXmitDiscards;
	portCountersG2->portXmitConstraintErrors     = portCounters->portXmitConstraintErrors;
	portCountersG2->portRcvRemotePhysicalErrors  = portCounters->portRcvRemotePhysicalErrors;
	portCountersG2->swPortCongestion             = portCounters->swPortCongestion;
	portCountersG2->portXmitWait                 = portCounters->portXmitWait;
	portCountersG2->portRcvFECN                  = portCounters->portRcvFECN;
	portCountersG2->portRcvBECN                  = portCounters->portRcvBECN;
	portCountersG2->portXmitTimeCong             = portCounters->portXmitTimeCong;
	portCountersG2->portXmitWastedBW             = portCounters->portXmitWastedBW;
	portCountersG2->portXmitWaitData             = portCounters->portXmitWaitData;
	portCountersG2->portRcvBubble                = portCounters->portRcvBubble;
	portCountersG2->portMarkFECN                 = portCounters->portMarkFECN;
	portCountersG2->linkErrorRecovery            = portCounters->linkErrorRecovery;
	portCountersG2->linkDowned                   = portCounters->linkDowned;
	portCountersG2->uncorrectableErrors          = portCounters->uncorrectableErrors;
	portCountersG2->lq.s.numLanesDown            = portCounters->lq.s.numLanesDown;
	portCountersG2->lq.s.linkQualityIndicator    = portCounters->lq.s.linkQualityIndicator;
}

#include "iba/public/ipackoff.h"

#if defined (__cplusplus)
};
#endif

#endif /* __IBA_STL_PM_H__ */
