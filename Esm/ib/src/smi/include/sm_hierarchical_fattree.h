/* BEGIN_ICS_COPYRIGHT7 ****************************************

Copyright (c) 2021-2024, Cornelis Networks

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
//
// FILE NAME
//	sm_hierarchical_fattree.h
//
// DESCRIPTION
//	This file contains the SM hierarchical fattree Routing SM definitions.
//
//===========================================================================//
#ifndef	_SM_HIERARCHICAL_FATTREE_H_
#define	_SM_HIERARCHICAL_FATTREE_H_

#define HLID_HFI_BITS_16B 7
#define HLID_SWITCH_IN_GROUP_BITS_16B 7
#define HLID_GROUP_BITS_16B 8
#define HLID_TRAFFIC_TYPE_BITS_16B 2
#define MAX_HLID_BITS 24

// Following three values will range from 0 to MAX_VALUE. This range is non inclusive of the end points. 
// 0 is not a valid index due to URT limitations and the 2^x th value falls out of range due to bit translation
// of x bit space
#define MAX_GROUPS (1<<HLID_GROUP_BITS_16B) // 2^HLID_GROUP_BITS_16B 
#define MAX_SWITCH_IN_GROUPS (1<<HLID_SWITCH_IN_GROUP_BITS_16B) // 2^HLID_SWITCH_IN_GROUP_BITS_16B
#define MAX_HFIS (1<<HLID_HFI_BITS_16B) //2^HLID_HFI_BITS_16B

#define MAX_ROWS_PER_ENTRY 4

#define HFT_DUMP_FILE_PATH "/var/log/HFT.txt"

typedef enum {
	INTER_GROUP_TABLE = 0,
	INTRA_GROUP_TABLE,
	TERMINAL_TABLE
} HierarchicalFatTreeTableType;

typedef struct _PerGroupPortGroup_t
{
	int groupwisePorts[MAX_GROUPS][STL_MAX_PORTS];
	int groupwisePortcount[MAX_GROUPS];
	int maxPortCount;
} PerGroupPortGroup_t;

typedef struct _PerIntraGroupSwitchPortGroup_t
{
	int switchwisePorts[MAX_SWITCH_IN_GROUPS][STL_MAX_PORTS];
	int switchwisePortcount[MAX_SWITCH_IN_GROUPS];
	int maxPortCount;
} PerIntraGroupSwitchPortGroup_t;

typedef struct _PerHFIPortGroup_t
{
	int hfiwisePorts[MAX_HFIS][STL_MAX_PORTS];
	int hfiwisePortcount[MAX_HFIS];
	int maxPortCount;
} PerHFIPortGroup_t;

typedef struct _FattreeSwitch
{
	FattreeGroupSwitchType_t swType; // Type of the switch: edge/aggregation
	uint16_t swIdx;				   // Index of the switch. Together with swType this variable identifies a switch's type and location in the group
	FattreeGroupType_t groupType;
	uint16_t groupIndex;
	FattreeGroupType_t secondaryGroupType;
	uint16_t secondaryGroupIndex;
	Node_t * switchp;
	PerIntraGroupSwitchPortGroup_t intraGroupPortGroup;
	PerIntraGroupSwitchPortGroup_t intraEdgeGroupPortGroup;
	PerGroupPortGroup_t interGroupPortGroup;
} FattreeSwitch_t;

typedef struct _Group_t
{
	FattreeSwitch_t * edgeSwitches;
	FattreeSwitch_t * aggSwitches;
	int groupIndex;
	int totalEdgeSwitch;
	int totalAggSwitch;
	FattreeGroupType_t groupType;
	boolean discoveryStatus;
} Group_t;

typedef struct _HierarchicalFattreeTopology_t
{
	Group_t * coreGroupList;
	Group_t * edgeGroupList;
	// maximum limits of the topology  based on different subfields of HLID
	uint32_t maxCoreGroups;
	uint32_t maxAggSwitchPerCoreGroups;
	uint32_t maxEdgeSwitchPerCoreGroups;
	uint32_t maxEdgeGroups;
	uint32_t maxAggSwitchPerEdgeGroups;
	uint32_t maxEdgeSwitchPerEdgeGroups;
	uint32_t maxNodesPerEdgeSwitch;
	// bits required in HLID for hierarchical fat tree structural information
	uint32_t bitForLMC;
	uint32_t bitForHFIs;
	uint32_t bitForCoreGroups;
	uint32_t bitForEdgeSwitchesInCoreGroups;
	uint32_t bitForAggSwitchesInCoreGroups;
	uint32_t bitForEdgeGroups;
	uint32_t bitForEdgeSwitchesInEdgeGroups;
	uint32_t bitForAggSwitchesInEdgeGroups;

	// Shifts and masks to get the sub fields of HLID from the packet header
	uint32_t hfiMask;
	uint32_t switchMask;
	uint32_t switchTypeMask;
	uint32_t groupMask;
	uint32_t groupTypeMask;
	uint8_t switchShift;
	uint8_t switchTypeShift;
	uint8_t groupShift;
	uint8_t groupTypeShift;

	// variable for Statistics
	uint64_t switchDiscoveryFailedCounter;
	uint64_t nodeDiscoveryFailedCounter;
	uint64_t switchPortDiscoveryFailedCounter;
	uint64_t nodePortDiscoveryFailedCounter;
} HierarchicalFattreeTopology_t;

inline boolean is_ft_switch_valid(FattreeSwitch_t * ftSwp)
{
	if ((ftSwp->swType < GROUP_BIT_SW_TYP_EDGE) || (ftSwp->swType > GROUP_BIT_SW_TYP_AGG)) return FALSE;
	if ((ftSwp->groupType < GROUP_TYPE_EDGE) || (ftSwp->swType > GROUP_TYPE_CORE)) return FALSE;
	if ((ftSwp->swIdx < 1) || (ftSwp->swIdx >= (MAX_SWITCH_IN_GROUPS - 1))) return FALSE;
	if ((ftSwp->groupIndex < 1) || (ftSwp->groupIndex >= (MAX_GROUPS - 1))) return FALSE;
	return TRUE;
}

inline int ports_used(int ports) {
	int maxPorts = MAX_ROWS_PER_ENTRY * OPORTS_PER_FDB_ENTRY;
	return Min(ports, maxPorts);
}


//************************* CSR Values related to Table control setup */
#define FT_RC_ADAPTIVE	0x4 // We only care about the adaptive bit (RC[2]), so this will also be used for the mask
#define FT_AT_GROUP_BIT	0x2 // Used for AtTarget
#define FT_AT_SW_BIT 	0x4 // Used for AtTarget
#define FT_AT_EDGE_GROUP_BIT 0x1 // Used for AtTarget in tier 2 of a 3 tier tree
#define FT_VL_BITS		0x0 // No need for VL Level changes as we should be at the same SC and VL for the entirety of a packet's route
#define FT_SELECT_NUM	5 	// Value tied to the size of the OPORT Select LUT (CURRENT VALUE IS NOT FINALIZED)


//************************* Constant and CSR Values related to Congestion and Telemetry */
#define MAX_USABLE_VL_FOR_HIERARCIHICAL_FATTREE 4

#endif // end _SM_HIERARCHICAL_FATTREE_H_

