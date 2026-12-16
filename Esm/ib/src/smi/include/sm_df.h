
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
//	sm_df.h
//
// DESCRIPTION
//	This file contains the SM Dragonfly Routing SM definitions.
//
//===========================================================================//

#ifndef	_SM_DF_H_
#define	_SM_DF_H_


typedef struct _DfNode {
	uint16_t	Group;		// The group the node belongs to
	uint16_t	GroupSwIdx;	// The switch index within the group the node belongs to
	Node_t*		switchp;
} DfNode_t;

typedef struct  _DfTopology {

	// TBD: Remove contiguous port types in config of DF.
	bitset_t		GlobalLinks;
	bitset_t		LocalLinks;
	bitset_t		ProcessorLinks;

	// Smallest masks which handles configured groups
	uint32_t		GroupMask;
	uint32_t		SwitchMask;
	uint32_t		HFIMask;
	uint8_t 		GroupShift;
	uint8_t			SwitchShift;

	// Used for setting up common HFTs
	STL_PORTMASK	ProcessorPortmask[STL_MAX_PORTMASK];
	STL_PORTMASK	LocalXPortmask[STL_MAX_PORTMASK];
	STL_PORTMASK	GlobalPortmask[STL_MAX_PORTMASK];

	// Is there a direct path between groups?
	uint32_t 		*dfGroupClosure;

	// Track groups with missing global links to reduce
	// overhead in routing setup
	bitset_t		GroupsMissingGlobal;

	// The following is to link switches by group
	Node_t			**group_head;	// array of linked lists of switches indexed by group
	Node_t			**group_tail;
} DfTopology_t;

#define	GroupBitMapsIndex(X,Y)	(((X) * sm_config.dfRouting.groups) + (Y))

static __inline__ void GroupClosureSet(int i, int j) {
	int ij = GroupBitMapsIndex(i,j);
	uint32_t *groupBits = ((DfTopology_t *)(sm_topop->routingModule->data))->dfGroupClosure;
	if (groupBits) groupBits[ij >> 5] |= 1 << (ij & 0x1f);
}

static __inline__ int GroupClosureTest(int i, int j) {
	int ij = GroupBitMapsIndex(i,j);
	uint32_t *groupBits = ((DfTopology_t *)(sm_topop->routingModule->data))->dfGroupClosure;
	return (groupBits ? ((groupBits[ij >> 5] & (1 << (ij & 0x1f))) ? 1 : 0) : 0);
}

// Traverse group switch list.
// Head/tail pointers part of DF Topology.
#define for_all_group_switches(TP,NP,group)					  \
	for (NP = (TP)->group_head[group]; NP != NULL; NP = NP->sw_next)

typedef enum {
	processor = 0,
	localx,
	global
} DfPortType;

typedef enum {
	local_min = 0,
	local_non_min,
	global_min,
	global_non_min,
	global_min_full
} DfTableType;

#define NON_MIN_TBL_FACTOR	4

// Table select bits
#define SEL_LOCAL_MIN		0x1
#define SEL_LOCAL_NMIN		0x2
#define SEL_GLOBAL_MIN		0x4
#define SEL_GLOBAL_NMINR	0x8
#define SEL_GLOBAL_NMINF	0x10

#define DF_SELECT_NUM		36
#define DF_VL_BITS			0x3

#define DF_RC_BITS			0x7
#define DF_RC_NMIN			0x1
#define DF_RC_BIAS			0x2
#define DF_RC_ADAPTIVE		0x4

#define SCEXT_OPORT_LOW		0x1
#define SCEXT_OPORT_HIGH	0x2

#endif

