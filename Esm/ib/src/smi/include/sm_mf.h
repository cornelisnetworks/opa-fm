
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

//===========================================================================//
//
// FILE NAME
//	sm_mf.h
//
// DESCRIPTION
//	This file contains the SM Megafly Routing SM definitions.
//
//===========================================================================//

#ifndef	_SM_MF_H_
#define	_SM_MF_H_


typedef struct _MfNode {
	uint16_t	Group;				// The group the node belongs to
	uint16_t	GroupSwIdx;			// The switch index within the group the node belongs to
	int			Tier;				// Edge or Core Tier
	bitset_t	Groups;				// What groups are connected to this node?
	int			NumPartitions;
	bitset_t	Partitions;			// Partitions this node participates in
	bitset_t	*PartitionLinks;	// Links per partition
	int			NotConnAllNextTier;	// Not connected to all switches at next tier within group
	Node_t*		switchp;
} MfNode_t;

typedef struct  _MfTopology {

	// On Core switches
	bitset_t		GlobalLinks;
	bitset_t		CoreLocalLinks;

	// On Edge switches
	bitset_t		EdgeLocalLinks;
	bitset_t		ProcessorLinks;

	uint8_t			ProcessorPortMap[MAX_STL_PORTS+1];

	// Smallest masks which handles configured groups
	uint32_t		GroupMask;
	uint32_t		SwitchMask;
	uint32_t		HFIMask;
	uint8_t 		GroupShift;
	uint8_t			SwitchShift;

	// used for partitioned fabric (from I/O to compute)
	uint32_t		GroupPartitionMask;
	uint8_t			GroupPartitionShift;
	uint8_t			GroupsInPartition;

	// used for compute/io partition in compute groups
	uint8_t			ComputePartition;
	uint8_t			IOPartition;

	uint8_t			cport;
	uint16_t		MaxGroup;
	uint16_t		MaxGroupInUse;

	// Used for setting up common HFTs
	STL_PORTMASK	ProcessorPortmask[STL_MAX_PORTMASK];
	STL_PORTMASK	CoreLocalPortmask[STL_MAX_PORTMASK];
	STL_PORTMASK	EdgeLocalPortmask[STL_MAX_PORTMASK];
	STL_PORTMASK	GlobalPortmask[STL_MAX_PORTMASK];

	// Is there a direct path between groups?
	uint32_t 		*mfGroupClosure;

	// Track groups with missing global links to reduce
	// overhead in routing setup
	bitset_t		GroupsInUse;
	bitset_t		GroupsMissingGlobal;
	bitset_t		GroupsLocalDisruption;

	// The following is to link switches by group
	Node_t			**groupHead;	// array of linked lists of switches indexed by group
	Node_t			**groupTail;
} MfTopology_t;

#define	GroupBitMapsIndex(X,Y)	(((X) * sm_config.mfRouting.groups) + (Y))

static __inline__ void GroupClosureSet(int i, int j) {
	int ij = GroupBitMapsIndex(i,j);
	uint32_t *groupBits = ((MfTopology_t *)(sm_topop->routingModule->data))->mfGroupClosure;
	if (groupBits) groupBits[ij >> 5] |= 1 << (ij & 0x1f);
}

static __inline__ int GroupClosureTest(int i, int j) {
	int ij = GroupBitMapsIndex(i,j);
	uint32_t *groupBits = ((MfTopology_t *)(sm_topop->routingModule->data))->mfGroupClosure;
	return (groupBits ? ((groupBits[ij >> 5] & (1 << (ij & 0x1f))) ? 1 : 0) : 0);
}

// Traverse group switch list.
// Head/tail pointers part of MF Topology.
#define for_all_group_switches(TP,NP,group)					  \
	for (NP = (TP)->groupHead[group]; NP != NULL; NP = NP->sw_next)

typedef enum {
	localTable = 0,
	localMinTable,
	globalMinTable,
	globalNonMinTable,
	globalMinRestrictedTable,
	overrideTable
} MfTableType;

// Table select bits
#define SEL_LOCAL					0x1
#define SEL_LOCAL_MIN				0x2
#define SEL_GLOBAL_MIN				0x4
#define SEL_GLOBAL_NMIN				0x8
#define SEL_GLOBAL_MINR				0x10

#define MF_SELECT_NUM				28
#define MF_LMIN_SELECT_NUM			22
#define MF_VL_BITS					0x1

#define MF_RC_BITS					0x7
#define MF_RC_NMIN					0x1
#define MF_RC_BIAS					0x2
#define MF_RC_ADAPTIVE				0x4

#define EDGE_TIER					1
#define CORE_TIER					2

#define MF_OVERRIDE_SMLID_ENTRY		0
#define MF_OVERRIDE_CPORT_ENTRY		1

#define MF_HASHRAND_MAX_SHIFT		59

#endif

