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
//
//

#include "ib_types.h"
#include "sm_l.h"
#include "sm_mf.h"
#include "sm_qos.h"


/////////////////////////////////////////////////////////////////////////////////////////////////////
//
//	Partition utilities
//

static inline int
isIoGroup(int group)
{
	return (group < sm_config.mfRouting.ioGroups);
}

//
static inline int
isIoSwitch(MfNode_t* mfSwp)
{
	return (sm_config.mfRouting.ioGroups &&
			isIoGroup(mfSwp->Group));
}

static inline int
isComputeGroup(int group)
{
	return (group >= sm_config.mfRouting.ioGroups);
}

static inline int
isComputeSwitch(MfNode_t* mfSwp)
{
	return !isIoSwitch(mfSwp);
}

static inline int
getComputePartition(MfTopology_t *mfTop, int group)
{
	return (group / mfTop->GroupsInPartition);
}

static inline int
getDstPartition(MfTopology_t *mfTop, MfNode_t *mfSwp, MfNode_t *mfNeighborSwp)
{
	if (!sm_config.mfRouting.ioPartitions)
		return 0;

	if (isComputeSwitch(mfSwp)) {
		if (isIoSwitch(mfNeighborSwp))
			return mfTop->IOPartition;
		else
			return mfTop->ComputePartition;
	}

	return (mfNeighborSwp->Group / mfTop->GroupsInPartition);
}

static inline int
isCoreInPartition(MfTopology_t *mfTop, Node_t* switchp, int partition)
{
	MfNode_t *mfSwp = (MfNode_t *)switchp->routingData;
	int partitionStartGroup = partition * mfTop->GroupsInPartition;

	int group = partition ?
				bitset_find_next_one(&mfSwp->Groups, partitionStartGroup-1) :
				bitset_find_first_one(&mfSwp->Groups);

	return (group >= partitionStartGroup && group < partitionStartGroup + mfTop->GroupsInPartition);
}

static inline int
switchesPerGroup(MfNode_t* mfSwp) {
	return (isIoSwitch(mfSwp) ?
						sm_config.mfRouting.ioSwitchesPerGroup :
						sm_config.mfRouting.switchesPerGroup);
}

static inline int
nodesPerSwitch(MfNode_t* mfSwp) {
	return (isIoSwitch(mfSwp) ?
						sm_config.mfRouting.ioNodesPerSwitch :
						sm_config.mfRouting.nodesPerSwitch);
}

static inline int
bitsForNodes(void) {
	int endpoints = (sm_config.mfRouting.ioNodesPerSwitch < sm_config.mfRouting.nodesPerSwitch ?
						sm_config.mfRouting.nodesPerSwitch :
						sm_config.mfRouting.ioNodesPerSwitch) + 1;

	return bitsForInteger(endpoints * (1 << sm_config.lmc));
}

static inline int
bitsForSwitches(void) {
	return (sm_config.mfRouting.ioSwitchesPerGroup < sm_config.mfRouting.switchesPerGroup ?
								bitsForInteger(sm_config.mfRouting.switchesPerGroup-1) :
								bitsForInteger(sm_config.mfRouting.ioSwitchesPerGroup-1));
}

// external routing module interface
static boolean
_requires_dr(Topology_t *topop, Node_t *switchp)
{
	if (switchp->nodeInfo.NodeType != NI_TYPE_SWITCH)
		return 0;

	return 1;
}

/////////////////////////////////////////////////////////////////////////////////////////////////////
//
//	LID/Group assignment methods
//
static inline int
getGroup(Topology_t * topop, Node_t *switchp, int *swIdx)
{
	if (sm_config.lid_strategy == LID_STRATEGY_TOPOLOGY) {
		// Get group from LID assigned via topology file
		MfTopology_t	*mfTop = (MfTopology_t *)topop->routingModule->data;
		Port_t *swportp = sm_get_port(switchp, 0);
		if (sm_valid_port(swportp)) {
			*swIdx = (swportp->portData->lid &  mfTop->SwitchMask) >> mfTop->SwitchShift;
			return (swportp->portData->lid & mfTop->GroupMask) >> mfTop->GroupShift;
		}
		return 0;
	}

	// Parse group from nodeDesc
	// First number in nodeDesc assumed to be the MF Group
	char* nodeDesc = (char*)switchp->nodeDesc.NodeString;
	char* swDesc = NULL;
	int c, num = -1;

	for (c = 0; c < strlen(nodeDesc); c++) {
		if ((nodeDesc[c] >= '0') && (nodeDesc[c] <= '9')) {
			if (c > 0) {
				num = strtoul(nodeDesc + c, &swDesc, 10);
				break;
			}
		}
	}

	// Second number in nodeDesc assumed to be the switch index within group
	if (swDesc) {
		for (c = 0; c < strlen(swDesc); c++) {
			if ((swDesc[c] >= '0') && (swDesc[c] <= '9')) {
				if (c > 0) {
					*swIdx = strtoul(swDesc + c, NULL, 10);
					break;
				}
			}
		}
	}

	return num;
}

static inline Status_t
addSwitchToGroup(Topology_t * topop, Node_t * switchp, int group, int swIdx)
{
	MfTopology_t	*mfTop = (MfTopology_t *)topop->routingModule->data;
	MfNode_t		*mfSwp;
	Status_t		status = VSTATUS_OK;

	if (switchp->routingData == NULL) {
		int i;
		status = vs_pool_alloc(&sm_pool, sizeof(MfNode_t), &switchp->routingData);
		if (status != VSTATUS_OK) {
			IB_LOG_ERRORRC("addSwitchToGroup: Failed to allocate storage for MF node structure; rc:", status);
			return status;
		}

		memset(switchp->routingData, 0, sizeof(MfNode_t));
		((MfNode_t*)switchp->routingData)->switchp = switchp;
		mfSwp = (MfNode_t*)switchp->routingData;

		// TBD remove hardcoded values
		mfSwp->NumPartitions = !sm_config.mfRouting.ioGroups ? 1 :
									(isIoGroup(group) ? sm_config.mfRouting.ioPartitions : 2); 

		// Setup switch data
		// Assumes all links to group are on same node
		if (!bitset_init(&sm_pool, &mfSwp->Groups, mfTop->MaxGroup) ||
			!bitset_init(&sm_pool, &mfSwp->Partitions, mfSwp->NumPartitions)) {
			return VSTATUS_BAD;
		}

		status = vs_pool_alloc(&sm_pool, sizeof(bitset_t) * mfSwp->NumPartitions, (void**)&mfSwp->PartitionLinks);
		if (status != VSTATUS_OK)
			return status;

		for (i=0; i<mfSwp->NumPartitions; i++) {
			if (!bitset_init(&sm_pool, &mfSwp->PartitionLinks[i], switchp->nodeInfo.NumPorts+1))
				return VSTATUS_BAD;
		}
	} else {
		mfSwp = (MfNode_t*)switchp->routingData;
	}

	mfSwp->Group = group;
	mfSwp->GroupSwIdx = swIdx;
	bitset_set(&mfTop->GroupsInUse, group);

	if (group > mfTop->MaxGroupInUse)
		mfTop->MaxGroupInUse = group;

	if (mfTop->groupTail[group] == NULL) {
		mfTop->groupHead[group] = switchp;
		mfTop->groupTail[group] = switchp;
		switchp->sw_next = NULL;
		switchp->sw_prev = NULL;
	} else {
		// Switch index within group based on discovery order.
		switchp->sw_next = NULL;
		switchp->sw_prev = mfTop->groupTail[group];
		mfTop->groupTail[group]->sw_next = switchp;
		mfTop->groupTail[group] = switchp;
	}

	return VSTATUS_OK;
}

static Status_t
queueSwitch(Topology_t *topop, Node_t *nodep)
{
	MfTopology_t	*mfTop = (MfTopology_t *)topop->routingModule->data;
	int				group = -1;
	int				swIdx = -1;

	if (nodep->nodeInfo.NodeType != NI_TYPE_SWITCH)
		return VSTATUS_OK;

	group = getGroup(topop, nodep, &swIdx);
	if (group == -1) {
		IB_LOG_ERROR_FMT(__func__, "Switch %s cannot discern group", sm_nodeDescString(nodep));
		return VSTATUS_BAD;
	}
	if (swIdx == -1) {
		IB_LOG_ERROR_FMT(__func__, "Switch %s cannot discern group switch index", sm_nodeDescString(nodep));
		return VSTATUS_BAD;
	}

	if (group >= mfTop->MaxGroup) {
		IB_LOG_ERROR_FMT(__func__, "Group %d exceeds configured group count of %d", group, mfTop->MaxGroup);
		return VSTATUS_BAD;
	}

	if (isComputeGroup(group)) {
		if (swIdx >= sm_config.mfRouting.switchesPerGroup) {
			IB_LOG_ERROR_FMT(__func__, "Switch %s swIdx %d exceeds configured switchesPerGroup %d",
								sm_nodeDescString(nodep), swIdx, sm_config.mfRouting.switchesPerGroup);
			return VSTATUS_BAD;
		}
	} else if (swIdx >= sm_config.mfRouting.ioSwitchesPerGroup) {
		IB_LOG_ERROR_FMT(__func__, "IO Switch %s swIdx %d exceeds configured IOSwitchesPerGroup %d",
							sm_nodeDescString(nodep), swIdx, sm_config.mfRouting.ioSwitchesPerGroup);
		return VSTATUS_BAD;
	}


	return addSwitchToGroup(topop, nodep, group, swIdx);
}

static inline int
getMappedPort(MfTopology_t *mfTop, int portIndex)
{
	if (portIndex == 0)
		return mfTop->cport >> sm_config.lmc;

	if (mfTop->ProcessorPortMap[portIndex] == 0xff) {
		// First time seeing this portIndex, map it to next available
		int i, logicalPort=1;
		for (i=0; i < MAX_STL_PORTS+1; i++) {
			if (mfTop->ProcessorPortMap[i] != 0xff)
				logicalPort++;
		}
		mfTop->ProcessorPortMap[portIndex] = logicalPort;
	}

	return mfTop->ProcessorPortMap[portIndex];
}

static inline int
getMappedLid(MfTopology_t *mfTop, int portIndex)
{
	if (portIndex == 0)
		return mfTop->cport;

	int logicalPort = getMappedPort(mfTop, portIndex);

	return (logicalPort * (1 << sm_config.lmc));
}


static STL_LID
_get_hierarchical_lid(Topology_t *topop, Node_t * nodep, const Port_t* portp)
{
	STL_LID			lid = STL_LID_RESERVED;
	MfTopology_t	*mfTop = (MfTopology_t *)topop->routingModule->data;
	MfNode_t		*mfSwp;
	int				groupShift, switchShift;

	switchShift = mfTop ? mfTop->SwitchShift : bitsForNodes();
	groupShift = mfTop ? mfTop->GroupShift : bitsForSwitches() + switchShift;

	if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {
		if (!nodep->routingData &&
			queueSwitch(topop, nodep) != VSTATUS_OK) {
			return lid;
		}

		mfSwp = (MfNode_t*)nodep->routingData;
		return (mfSwp->Group<<groupShift) | (mfSwp->GroupSwIdx<<switchShift) | getMappedLid(mfTop, portp->portno);
	}

	Node_t *swp = sm_find_node(sm_topop, portp->nodeno);
	if (!swp) {
		// Neighbor not yet known.  If this is HSM, pick up the LID from config.
		if (nodep->index == 0 && portp->index == sm_config.port) {
			lid = (sm_config.lid != STL_LID_RESERVED) ? sm_config.lid : (1<<sm_config.lmc);
		} else {
			IB_LOG_ERROR_FMT( __func__,
					"Failed to find neighbor node %d from NodeGUID "FMT_U64" Port %d"FMT_PN", please configure SM LID",
					portp->nodeno, nodep->nodeInfo.NodeGUID, portp->index, sm_GetLogPortName(portp));
		}

	} else if (swp->nodeInfo.NodeType == NI_TYPE_SWITCH) {
		mfSwp = (MfNode_t*)swp->routingData;
		lid = (mfSwp->Group<<groupShift) | (mfSwp->GroupSwIdx<<switchShift) | getMappedLid(mfTop, portp->portno);
	}

	return lid;
}

/////////////////////////////////////////////////////////////////////////////////////////////////////
//
//	Oport select setup methods
//
static inline int
get_oportSelect(HFT_SELECT_DATA* sel)
{
	sel->AsReg32	= 0;
	sel->s.RC		= MF_RC_BITS;
	sel->s.VLLevel	= MF_VL_BITS;
	sel->s.AtTarget = SEL_LOCAL_MIN | SEL_LOCAL;		// At group for local min and local
	sel->s.XBit0	= SEL_LOCAL | SEL_GLOBAL_NMIN;		// Extended bit in used in mf

	if (!sm_config.mfRouting.useLocalMin) {
		sel->s.XBit0 |= SEL_GLOBAL_MIN;					// includes gmin bit
		return MF_SELECT_NUM;
	}

	return MF_LMIN_SELECT_NUM;
}

static void
setupLminTableSelects(Topology_t * topop, Node_t* switchp, int numEntries, STL_HFT_SELECT *sel)
{
	// Are we at destination, down routing at switch
	sel[0].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// At group, at switch
	sel[0].Compare.s.AtTarget	= SEL_LOCAL_MIN | SEL_LOCAL;
	sel[0].Action				= HFT_SEL_1MIN_TBL0;				// oport0 from Local table

	// Minimal Routing (RC=000)
	sel[1].Mask.s.RC			= MF_RC_NMIN | MF_RC_ADAPTIVE;
	sel[1].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// At group, not switch
	sel[1].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[1].Mask.s.XBit0			= SEL_LOCAL;						// Local extended bit not set
	sel[1].Override				= STL_OVERRIDE_MINIMAL;				// Override in use
	sel[1].Action				= HFT_SEL_1MIN_TBL1;				// oport0 from LMIN table

	sel[2].Mask.s.RC			= MF_RC_NMIN | MF_RC_ADAPTIVE;
	sel[2].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// At group, not switch
	sel[2].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[2].Mask.s.XBit0			= SEL_LOCAL;						// Local extended bit set
	sel[2].Compare.s.XBit0		= SEL_LOCAL;						//
	sel[2].Action				= HFT_SEL_1MIN_TBL0;				// oport0 from Local table

	sel[3].Mask.s.RC			= MF_RC_NMIN | MF_RC_ADAPTIVE;
	sel[3].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// Not at group
	sel[3].Override				= STL_OVERRIDE_MINIMAL;				// Override in use
	sel[3].Action				= HFT_SEL_1MIN_TBL2;				// oport0 from GMIN table

	// Adaptive Minimal Routing (RC=100)
	sel[4].Mask.s.RC			= MF_RC_BITS;
	sel[4].Compare.s.RC			= MF_RC_ADAPTIVE;
	sel[4].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// At group, not switch
	sel[4].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[4].Mask.s.XBit0			= SEL_LOCAL;						// Local extended bit not set
	sel[4].Override				= STL_OVERRIDE_MINIMAL;				// Override in use
	sel[4].Action				= HFT_SEL_2MIN_TBL1;				// oport0/1 from LMIN table

	sel[5].Mask.s.RC			= MF_RC_BITS;
	sel[5].Compare.s.RC			= MF_RC_ADAPTIVE;
	sel[5].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// At group, not switch
	sel[5].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[5].Mask.s.XBit0			= SEL_LOCAL;						// Local extended bit set
	sel[5].Compare.s.XBit0		= SEL_LOCAL;						//
	sel[5].Action				= HFT_SEL_1MIN_TBL0;				// oport0 from Local table

	sel[6].Mask.s.RC			= MF_RC_BITS;
	sel[6].Compare.s.RC			= MF_RC_ADAPTIVE;
	sel[6].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// Not at group
	sel[6].Override				= STL_OVERRIDE_MINIMAL;				// Override in use
	sel[6].Action				= HFT_SEL_2MIN_TBL2;				// oport0/1 from GMIN table

	// Det Non-Minimal (RC=001)
	sel[7].Mask.s.RC			= MF_RC_NMIN | MF_RC_ADAPTIVE;
	sel[7].Compare.s.RC			= MF_RC_NMIN;
	sel[7].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// At group, not switch
	sel[7].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[7].Mask.s.XBit0			= SEL_LOCAL;						// Local extended bit not set
	sel[7].Override				= STL_OVERRIDE_MINIMAL;				// Override in use
	sel[7].Action				= HFT_SEL_1MIN_TBL1;				// oport0 from LMIN table

	sel[8].Mask.s.RC			= MF_RC_NMIN | MF_RC_ADAPTIVE;
	sel[8].Compare.s.RC			= MF_RC_NMIN;
	sel[8].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// At group, not switch
	sel[8].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[8].Mask.s.XBit0			= SEL_LOCAL;						// Local extended bit set
	sel[8].Compare.s.XBit0		= SEL_LOCAL;						//
	sel[8].Action				= HFT_SEL_1MIN_TBL0;				// oport0 from Local table

	sel[9].Mask.s.RC			= MF_RC_NMIN | MF_RC_ADAPTIVE;
	sel[9].Compare.s.RC			= MF_RC_NMIN;
	sel[9].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// Not at group
	sel[9].Mask.s.XBit0			= SEL_GLOBAL_NMIN;					// GNON extended bit not set
	sel[9].Override				= STL_OVERRIDE_MINIMAL;				// Override in use
	sel[9].Action				= HFT_SEL_1MIN_TBL2;				// oport0 from GMIN table

	sel[10].Mask.s.RC			= MF_RC_NMIN | MF_RC_ADAPTIVE;
	sel[10].Compare.s.RC		= MF_RC_NMIN;
	sel[10].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// Not at group
	sel[10].Mask.s.VLLevel		= 0x1;								// VL level 0
	sel[10].Mask.s.XBit0		= SEL_GLOBAL_NMIN;					// GNON extended bit set
	sel[10].Compare.s.XBit0		= SEL_GLOBAL_NMIN;					//
	sel[10].Mask.s.VLLevel		= 0x1;								// VL level 0
	sel[10].Override			= STL_OVERRIDE_NON_MINIMAL;			// Override in use
	sel[10].Action				= HFT_SEL_1NMIN_TBL3;				// oport2 from GNON table

	sel[11].Mask.s.RC			= MF_RC_NMIN | MF_RC_ADAPTIVE;
	sel[11].Compare.s.RC		= MF_RC_NMIN;
	sel[11].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// Not at group
	sel[11].Mask.s.XBit0		= SEL_GLOBAL_NMIN;					// GNON extended bit set
	sel[11].Compare.s.XBit0		= SEL_GLOBAL_NMIN;					//
	sel[11].Mask.s.VLLevel		= 0x1;								// VL level 1
	sel[11].Compare.s.VLLevel	= 0x1;								//
	sel[11].Override			= STL_OVERRIDE_MINIMAL;				// Override in use
	sel[11].Action				= HFT_SEL_1MIN_TBL2;				// oport0 from GMIN table

	// ADT Non-Minimal (RC=101)
	sel[12].Mask.s.RC			= MF_RC_BITS;
	sel[12].Compare.s.RC		= MF_RC_ADAPTIVE | MF_RC_NMIN;
	sel[12].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// At group, not switch
	sel[12].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[12].Mask.s.XBit0		= SEL_LOCAL;						// Local extended bit not set
	sel[12].Override			= STL_OVERRIDE_MINIMAL;				// Override in use
	sel[12].Action				= HFT_SEL_2MIN_TBL1;				// oport0/1 from LMIN table

	sel[13].Mask.s.RC			= MF_RC_BITS;
	sel[13].Compare.s.RC		= MF_RC_ADAPTIVE | MF_RC_NMIN;
	sel[13].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// At group, not switch
	sel[13].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[13].Mask.s.XBit0		= SEL_LOCAL;						// Local extended bit set
	sel[13].Compare.s.XBit0		= SEL_LOCAL;						//
	sel[13].Action				= HFT_SEL_2MIN_TBL0;				// oport0/1 from Local table

	sel[14].Mask.s.RC			= MF_RC_BITS;
	sel[14].Compare.s.RC		= MF_RC_ADAPTIVE | MF_RC_NMIN;
	sel[14].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// Not at group
	sel[14].Mask.s.XBit0		= SEL_GLOBAL_NMIN;					// GNON extended bit not set
	sel[14].Override			= STL_OVERRIDE_MINIMAL;				// Override in use for GNON
	sel[14].Action				= HFT_SEL_2MIN_TBL2;				// oport0/1 from GMIN table

	sel[15].Mask.s.RC			= MF_RC_BITS;
	sel[15].Compare.s.RC		= MF_RC_ADAPTIVE | MF_RC_NMIN;
	sel[15].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// Not at group
	sel[15].Mask.s.XBit0		= SEL_GLOBAL_NMIN;					// GNON extended bit set
	sel[15].Compare.s.XBit0		= SEL_GLOBAL_NMIN;					//
	sel[15].Mask.s.VLLevel		= 0x1;								// VL level 0
	sel[15].Override			= STL_OVERRIDE_NON_MINIMAL;			// Override in use for GNON
	sel[15].Action				= HFT_SEL_2NMIN_TBL3;				// oport2/3 from GNON table

	sel[16].Mask.s.RC			= MF_RC_BITS;
	sel[16].Compare.s.RC		= MF_RC_ADAPTIVE | MF_RC_NMIN;
	sel[16].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// Not at group
	sel[16].Mask.s.XBit0		= SEL_GLOBAL_NMIN;					// GNON extended bit set
	sel[16].Compare.s.XBit0		= SEL_GLOBAL_NMIN;					//
	sel[16].Mask.s.VLLevel		= 0x1;								// VL level 1
	sel[16].Compare.s.VLLevel	= 0x1;								//
	sel[16].Override			= STL_OVERRIDE_MINIMAL;				// Override in use for GMIN
	sel[16].Action				= HFT_SEL_2MIN_TBL2;				// oport0/1 from GMIN table

	// Full ADT Non-Minimal (RC=11x)
	sel[17].Mask.s.RC			= MF_RC_BIAS | MF_RC_ADAPTIVE;
	sel[17].Compare.s.RC		= MF_RC_BIAS | MF_RC_ADAPTIVE;
	sel[17].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// At group, not switch
	sel[17].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[17].Mask.s.XBit0		= SEL_LOCAL;						// Local extended bit set
	sel[17].Compare.s.XBit0		= SEL_LOCAL;						//
	sel[17].Action				= HFT_SEL_1MIN_TBL0;				// oport0 from Local table

	sel[18].Mask.s.RC			= MF_RC_BIAS | MF_RC_ADAPTIVE;
	sel[18].Compare.s.RC		= MF_RC_BIAS | MF_RC_ADAPTIVE;
	sel[18].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// At group, not switch
	sel[18].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[18].Mask.s.XBit0		= SEL_LOCAL;						// Local extended bit not set
	sel[18].Override			= STL_OVERRIDE_MINIMAL;				// Override in use
	sel[18].Action				= HFT_SEL_2MIN_TBL1;				// oport0/1 from LMIN table

	sel[19].Mask.s.RC			= MF_RC_BIAS | MF_RC_ADAPTIVE;
	sel[19].Compare.s.RC		= MF_RC_BIAS | MF_RC_ADAPTIVE;
	sel[19].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// Not at group
	sel[19].Mask.s.XBit0		= SEL_GLOBAL_NMIN;					// GNON extended bit not set
	sel[19].Override			= STL_OVERRIDE_MINIMAL;				// Override in use
	sel[19].Action				= HFT_SEL_2MIN_TBL2;				// oport0/1 from GMIN

	sel[20].Mask.s.RC			= MF_RC_BIAS | MF_RC_ADAPTIVE;
	sel[20].Compare.s.RC		= MF_RC_BIAS | MF_RC_ADAPTIVE;
	sel[20].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// Not at group
	sel[20].Mask.s.VLLevel		= 0x1;								// VL level 0
	sel[20].Mask.s.XBit0		= SEL_GLOBAL_NMIN;					// GNON extended bit set
	sel[20].Compare.s.XBit0		= SEL_GLOBAL_NMIN;					//
	sel[19].Override			= STL_OVERRIDE_ANY;					// Override in use
	sel[20].Action				= HFT_SEL_2MIN4_2NMIN3;				// oport0/1 from GMINR, port2/3 from GNON

	sel[21].Mask.s.RC			= MF_RC_BIAS | MF_RC_ADAPTIVE;
	sel[21].Compare.s.RC		= MF_RC_BIAS | MF_RC_ADAPTIVE;
	sel[21].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// Not at group
	sel[21].Mask.s.VLLevel		= 0x1;								// VL level 1
	sel[21].Compare.s.VLLevel	= 0x1;								//
	sel[21].Mask.s.XBit0		= SEL_GLOBAL_NMIN;					// GNON extended bit set
	sel[21].Compare.s.XBit0		= SEL_GLOBAL_NMIN;					//
	sel[21].Override			= STL_OVERRIDE_MINIMAL;				// Override in use
	sel[21].Action				= HFT_SEL_2MIN_TBL2;				// oport0/1 from GMIN
}

static Status_t
_get_hierarchical_selects(Topology_t * topop, Node_t* switchp, HFT_SELECT_DATA* oportSelectMask,
			int* numEntries, STL_HFT_SELECT **hftSelects)
{
	STL_HFT_SELECT *sel;

	*numEntries = get_oportSelect(oportSelectMask);

	if (vs_pool_alloc(&sm_pool, sizeof(STL_HFT_SELECT) * (*numEntries), (void *) &sel) != VSTATUS_OK)
		return VSTATUS_BAD;

	memset(sel, 0, sizeof(STL_HFT_SELECT) * (*numEntries));
	*hftSelects = sel;

	if (sm_config.mfRouting.useLocalMin) {
		setupLminTableSelects(topop, switchp, *numEntries, sel);
		return VSTATUS_OK;
	}

	// Are we at destination, down routing at switch
	sel[0].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// At group, at switch
	sel[0].Compare.s.AtTarget	= SEL_LOCAL_MIN | SEL_LOCAL;
	sel[0].Action				= HFT_SEL_1MIN_TBL0;				// oport0 from Local table

	// Minimal Routing (RC=000)
	sel[1].Mask.s.RC			= MF_RC_NMIN | MF_RC_ADAPTIVE;
	sel[1].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// At group, not switch
	sel[1].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[1].Mask.s.XBit0			= SEL_LOCAL;						// Local extended bit not set
	sel[1].Override				= STL_OVERRIDE_MINIMAL;				// Override in use
	sel[1].Action				= HFT_SEL_1MIN_TBL1;				// oport0 from LMIN table

	sel[2].Mask.s.RC			= MF_RC_NMIN | MF_RC_ADAPTIVE;
	sel[2].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// At group, not switch
	sel[2].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[2].Mask.s.XBit0			= SEL_LOCAL;						// Local extended bit set
	sel[2].Compare.s.XBit0		= SEL_LOCAL;						//
	sel[2].Action				= HFT_SEL_1MIN_TBL0;				// oport0 from Local table

	sel[3].Mask.s.RC			= MF_RC_NMIN | MF_RC_ADAPTIVE;
	sel[3].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// Not at group
	sel[3].Override				= STL_OVERRIDE_MINIMAL;				// Override in use
	sel[3].Action				= HFT_SEL_1MIN_TBL2;				// oport0 from GMIN table

	// Adaptive Minimal Routing (RC=100)
	sel[4].Mask.s.RC			= MF_RC_BITS;
	sel[4].Compare.s.RC			= MF_RC_ADAPTIVE;
	sel[4].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// At group, not switch
	sel[4].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[4].Mask.s.XBit0			= SEL_LOCAL;						// Local extended bit not set
	sel[4].Override				= STL_OVERRIDE_MINIMAL;				// Override in use
	sel[4].Action				= HFT_SEL_2MIN_TBL1;				// oport0/1 from LMIN table

	sel[5].Mask.s.RC			= MF_RC_BITS;
	sel[5].Compare.s.RC			= MF_RC_ADAPTIVE;
	sel[5].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// At group, not switch
	sel[5].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[5].Mask.s.XBit0			= SEL_LOCAL;						// Local extended bit set
	sel[5].Compare.s.XBit0		= SEL_LOCAL;						//
	sel[5].Action				= HFT_SEL_1MIN_TBL0;				// oport0 from Local table

	sel[6].Mask.s.RC			= MF_RC_BITS;
	sel[6].Compare.s.RC			= MF_RC_ADAPTIVE;
	sel[6].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// Not at group
	sel[6].Override				= STL_OVERRIDE_MINIMAL;				// Override in use
	sel[6].Action				= HFT_SEL_2MIN_TBL2;				// oport0/1 from GMIN table

	// Det Non-Minimal (RC=001)
	sel[7].Mask.s.RC			= MF_RC_NMIN | MF_RC_ADAPTIVE;
	sel[7].Compare.s.RC			= MF_RC_NMIN;
	sel[7].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// At group, not switch
	sel[7].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[7].Mask.s.XBit0			= SEL_LOCAL;						// Local extended bit set
	sel[7].Compare.s.XBit0		= SEL_LOCAL;						//
	sel[7].Action				= HFT_SEL_1NMIN_TBL0;				// oport2 from Local table

	sel[8].Mask.s.RC			= MF_RC_NMIN | MF_RC_ADAPTIVE;
	sel[8].Compare.s.RC			= MF_RC_NMIN;
	sel[8].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// At group, not switch
	sel[8].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[8].Mask.s.XBit0			= SEL_LOCAL | SEL_GLOBAL_MIN;		// Local extended bit not set, global min not set
	sel[8].Override				= STL_OVERRIDE_MINIMAL;				// Override in use
	sel[8].Action				= HFT_SEL_1MIN_TBL1;				// oport0 from LMIN table

	sel[9].Mask.s.RC			= MF_RC_NMIN | MF_RC_ADAPTIVE;
	sel[9].Compare.s.RC			= MF_RC_NMIN;
	sel[9].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// At group, not switch
	sel[9].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[9].Mask.s.XBit0			= SEL_LOCAL | SEL_GLOBAL_MIN;		// Local extended bit not set
	sel[9].Compare.s.XBit0		= SEL_GLOBAL_MIN;					// GMIN bit set
	sel[9].Mask.s.VLLevel		= 0x1;								// VL level 0
	sel[9].Override				= STL_OVERRIDE_MINIMAL;				// Override in use
	sel[9].Action				= HFT_SEL_1MIN_TBL2;				// oport0 from GMIN

	sel[10].Mask.s.RC			= MF_RC_NMIN | MF_RC_ADAPTIVE;
	sel[10].Compare.s.RC		= MF_RC_NMIN;
	sel[10].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// At group, not switch
	sel[10].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[10].Mask.s.XBit0		= SEL_LOCAL | SEL_GLOBAL_MIN;		// Local extended bit not set
	sel[10].Compare.s.XBit0		= SEL_GLOBAL_MIN;					// GMIN bit set
	sel[10].Mask.s.VLLevel		= 0x1;
	sel[10].Compare.s.VLLevel	= 0x1;								// VL level 1
	sel[11].Override			= STL_OVERRIDE_MINIMAL;				// Override in use
	sel[10].Action				= HFT_SEL_1MIN_TBL1;				// oport0 from LMIN

	sel[11].Mask.s.RC			= MF_RC_NMIN | MF_RC_ADAPTIVE;
	sel[11].Compare.s.RC		= MF_RC_NMIN;
	sel[11].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// Not at group
	sel[11].Mask.s.XBit0		= SEL_GLOBAL_NMIN;					// GNON extended bit not set
	sel[11].Override			= STL_OVERRIDE_MINIMAL;				// Override in use
	sel[11].Action				= HFT_SEL_1MIN_TBL2;				// oport0 from GMIN table

	sel[12].Mask.s.RC			= MF_RC_NMIN | MF_RC_ADAPTIVE;
	sel[12].Compare.s.RC		= MF_RC_NMIN;
	sel[12].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// Not at group
	sel[12].Mask.s.VLLevel		= 0x1;								// VL level 0
	sel[12].Mask.s.XBit0		= SEL_GLOBAL_NMIN;					// GNON extended bit set
	sel[12].Compare.s.XBit0		= SEL_GLOBAL_NMIN;					//
	sel[12].Mask.s.VLLevel		= 0x1;								// VL level 0
	sel[12].Override			= STL_OVERRIDE_NON_MINIMAL;			// Override in use
	sel[12].Action				= HFT_SEL_1NMIN_TBL3;				// oport2 from GNON table

	sel[13].Mask.s.RC			= MF_RC_NMIN | MF_RC_ADAPTIVE;
	sel[13].Compare.s.RC		= MF_RC_NMIN;
	sel[13].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// Not at group
	sel[13].Mask.s.XBit0		= SEL_GLOBAL_NMIN;					// GNON extended bit set
	sel[13].Compare.s.XBit0		= SEL_GLOBAL_NMIN;					//
	sel[13].Mask.s.VLLevel		= 0x1;								// VL level 1
	sel[13].Compare.s.VLLevel	= 0x1;								//
	sel[13].Override			= STL_OVERRIDE_MINIMAL;				// Override in use
	sel[13].Action				= HFT_SEL_1MIN_TBL2;				// oport0 from GMIN table

	// ADT Non-Minimal (RC=101)
	sel[14].Mask.s.RC			= MF_RC_BITS;
	sel[14].Compare.s.RC		= MF_RC_ADAPTIVE | MF_RC_NMIN;
	sel[14].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// At group, not switch
	sel[14].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[14].Mask.s.XBit0		= SEL_LOCAL;						// Local extended bit set
	sel[14].Compare.s.XBit0		= SEL_LOCAL;						//
	sel[14].Action				= HFT_SEL_2MIN_TBL0;				// oport0/1 from Local table

	sel[15].Mask.s.RC			= MF_RC_BITS;
	sel[15].Compare.s.RC		= MF_RC_ADAPTIVE | MF_RC_NMIN;
	sel[15].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// At group, not switch
	sel[15].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[15].Mask.s.XBit0		= SEL_LOCAL | SEL_GLOBAL_MIN;		// Local extended bit not set, global min not set
	sel[15].Override			= STL_OVERRIDE_MINIMAL;				// Override in use
	sel[15].Action				= HFT_SEL_2MIN_TBL1;				// oport0/1 from LMIN table

	sel[16].Mask.s.RC			= MF_RC_BITS;
	sel[16].Compare.s.RC		= MF_RC_ADAPTIVE | MF_RC_NMIN;
	sel[16].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// At group, not switch
	sel[16].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[16].Mask.s.XBit0		= SEL_LOCAL | SEL_GLOBAL_MIN;		// Local extended bit not set
	sel[16].Compare.s.XBit0		= SEL_GLOBAL_MIN;					// GMIN bit set
	sel[16].Mask.s.VLLevel		= 0x1;								// VL level 0
	sel[16].Override			= STL_OVERRIDE_MINIMAL;				// Override in use
	sel[16].Action				= HFT_SEL_2MIN_TBL2;				// oport0/1 from GMIN

	sel[17].Mask.s.RC			= MF_RC_BITS;
	sel[17].Compare.s.RC		= MF_RC_ADAPTIVE | MF_RC_NMIN;
	sel[17].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// At group, not switch
	sel[17].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[17].Mask.s.XBit0		= SEL_LOCAL | SEL_GLOBAL_MIN;		// Local extended bit not set
	sel[17].Compare.s.XBit0		= SEL_GLOBAL_MIN;					// GMIN bit set
	sel[17].Mask.s.VLLevel		= 0x1;
	sel[17].Compare.s.VLLevel	= 0x1;								// VL level 1
	sel[17].Override			= STL_OVERRIDE_MINIMAL;				// Override in use
	sel[17].Action				= HFT_SEL_2MIN_TBL1;				// 2 from LMIN

	sel[18].Mask.s.RC			= MF_RC_BITS;
	sel[18].Compare.s.RC		= MF_RC_ADAPTIVE | MF_RC_NMIN;
	sel[18].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// Not at group
	sel[18].Mask.s.XBit0		= SEL_GLOBAL_NMIN;					// GNON extended bit not set
	sel[18].Override			= STL_OVERRIDE_MINIMAL;				// Override in use
	sel[18].Action				= HFT_SEL_2MIN_TBL2;				// oport0/1 from GMIN table

	sel[19].Mask.s.RC			= MF_RC_BITS;
	sel[19].Compare.s.RC		= MF_RC_ADAPTIVE | MF_RC_NMIN;
	sel[19].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// Not at group
	sel[19].Mask.s.XBit0		= SEL_GLOBAL_NMIN;					// GNON extended bit set
	sel[19].Compare.s.XBit0		= SEL_GLOBAL_NMIN;					//
	sel[19].Mask.s.VLLevel		= 0x1;								// VL level 0
	sel[19].Override			= STL_OVERRIDE_NON_MINIMAL;			// Override in use for GNON
	sel[19].Action				= HFT_SEL_2NMIN_TBL3;				// oport2/3 from GNON table

	sel[20].Mask.s.RC			= MF_RC_BITS;
	sel[20].Compare.s.RC		= MF_RC_ADAPTIVE | MF_RC_NMIN;
	sel[20].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// Not at group
	sel[20].Mask.s.XBit0		= SEL_GLOBAL_NMIN;					// GNON extended bit set
	sel[20].Compare.s.XBit0		= SEL_GLOBAL_NMIN;					//
	sel[20].Mask.s.VLLevel		= 0x1;								// VL level 1
	sel[20].Compare.s.VLLevel	= 0x1;								//
	sel[20].Override			= STL_OVERRIDE_MINIMAL;				// Override in use
	sel[20].Action				= HFT_SEL_2MIN_TBL2;				// oport0/1 from GMIN table

	// Full ADT Non-Minimal (RC=11x)
	sel[21].Mask.s.RC			= MF_RC_BIAS | MF_RC_ADAPTIVE;
	sel[21].Compare.s.RC		= MF_RC_BIAS | MF_RC_ADAPTIVE;
	sel[21].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// At group, not switch
	sel[21].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[21].Mask.s.XBit0		= SEL_LOCAL;						// Local extended bit set
	sel[21].Compare.s.XBit0		= SEL_LOCAL;						//
	sel[21].Action				= HFT_SEL_1MIN_TBL0;				// oport0 from Local table

	sel[22].Mask.s.RC			= MF_RC_BIAS | MF_RC_ADAPTIVE;
	sel[22].Compare.s.RC		= MF_RC_BIAS | MF_RC_ADAPTIVE;
	sel[22].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// At group, not switch
	sel[22].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[22].Mask.s.XBit0		= SEL_LOCAL | SEL_GLOBAL_MIN;		// Local extended bit not set, global min not set
	sel[22].Override			= STL_OVERRIDE_MINIMAL;				// Override in use
	sel[22].Action				= HFT_SEL_2MIN_TBL1;				// oport0/1 from LMIN table

	sel[23].Mask.s.RC			= MF_RC_BIAS | MF_RC_ADAPTIVE;
	sel[23].Compare.s.RC		= MF_RC_BIAS | MF_RC_ADAPTIVE;
	sel[23].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// At group, not switch
	sel[23].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[23].Mask.s.XBit0		= SEL_LOCAL | SEL_GLOBAL_MIN;		// Local extended bit not set
	sel[23].Compare.s.XBit0		= SEL_GLOBAL_MIN;					// GMIN bit set
	sel[23].Mask.s.VLLevel		= 0x1;								// VL level 0
	sel[23].Override			= STL_OVERRIDE_ANY;					// Override in use
	sel[23].Action				= HFT_SEL_2MIN1_2NMIN2;				// 2 from LMIN, 2 from GMIN

	sel[24].Mask.s.RC			= MF_RC_BIAS | MF_RC_ADAPTIVE;
	sel[24].Compare.s.RC		= MF_RC_BIAS | MF_RC_ADAPTIVE;
	sel[24].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// At group, not switch
	sel[24].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[24].Mask.s.XBit0		= SEL_LOCAL | SEL_GLOBAL_MIN;		// Local extended bit not set
	sel[24].Compare.s.XBit0		= SEL_GLOBAL_MIN;					// GMIN bit set
	sel[24].Mask.s.VLLevel		= 0x1;
	sel[24].Compare.s.VLLevel	= 0x1;								// VL level 1
	sel[24].Override			= STL_OVERRIDE_MINIMAL;				// Override in use
	sel[24].Action				= HFT_SEL_2MIN_TBL1;				// oport0/1 from LMIN

	sel[25].Mask.s.RC			= MF_RC_BIAS | MF_RC_ADAPTIVE;
	sel[25].Compare.s.RC		= MF_RC_BIAS | MF_RC_ADAPTIVE;
	sel[25].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// Not at group
	sel[25].Mask.s.XBit0		= SEL_GLOBAL_NMIN;					// GNON extended not set
	sel[25].Override			= STL_OVERRIDE_MINIMAL;				// Override in use for GNON
	sel[25].Action				= HFT_SEL_2MIN_TBL2;				// oport0/1 from GMIN

	sel[26].Mask.s.RC			= MF_RC_BIAS | MF_RC_ADAPTIVE;
	sel[26].Compare.s.RC		= MF_RC_BIAS | MF_RC_ADAPTIVE;
	sel[26].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// Not at group
	sel[26].Mask.s.VLLevel		= 0x1;								// VL level 0
	sel[26].Mask.s.XBit0		= SEL_GLOBAL_NMIN;					// GNON extended bit set
	sel[26].Compare.s.XBit0		= SEL_GLOBAL_NMIN;					//
	sel[26].Override			= STL_OVERRIDE_ANY;					// Override in use
	sel[26].Action				= HFT_SEL_2MIN4_2NMIN3;				// oport0/1 from GMINR, oport2/3 from GNON

	sel[27].Mask.s.RC			= MF_RC_BIAS | MF_RC_ADAPTIVE;
	sel[27].Compare.s.RC		= MF_RC_BIAS | MF_RC_ADAPTIVE;
	sel[27].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL;		// Not at group
	sel[27].Mask.s.VLLevel		= 0x1;								// VL level 1
	sel[27].Compare.s.VLLevel	= 0x1;								//
	sel[27].Mask.s.XBit0		= SEL_GLOBAL_NMIN;					// GNON extended bit set
	sel[27].Compare.s.XBit0		= SEL_GLOBAL_NMIN;					//
	sel[27].Override			= STL_OVERRIDE_MINIMAL;				// Override in use for GNON
	sel[27].Action				= HFT_SEL_2MIN_TBL2;				// oport0/1 from GMIN

	return VSTATUS_OK;
}

/////////////////////////////////////////////////////////////////////////////////////////////////////
//
//	Deadlock avoidance methods
//
static int
_num_routing_scs(int sls, boolean mc_sl)
{
	if (mc_sl) return 1;

	return 2;
}

static Status_t
_select_scsc_map(Topology_t *topop, Node_t *switchp, int secondary, int *numBlocks, STL_SCSC_MULTISET** scscmap)
{
	MfTopology_t	*mfTop = (MfTopology_t *)topop->routingModule->data;
	Status_t		status = VSTATUS_OK;
	int				i, e, sl, sc;
	int				firstSC=-1;
	Port_t 			*ingressPortp = NULL;
	STL_SCSC_MULTISET *scsc=NULL;
	STL_SCSCMAP		scscPlus1;
	STL_SCSCMAP		scscNoChg;
	STL_SCSCMAP		*egressMap;
	int				block=0;
	int				needsSet=0;
	int				sendToPorts = 0;
	bitset_t		linkSLsInuse;
	MfNode_t*		mfSwp = (MfNode_t*)switchp->routingData;

	*numBlocks = 0;

	if (topology_passcount && !topology_switch_port_changes)
		return VSTATUS_OK;

	if (vs_pool_alloc(&sm_pool, sizeof(STL_SCSC_MULTISET)*4, (void *) &scsc) != VSTATUS_OK) {
		return VSTATUS_BAD;
	}

	memset(scsc, 0, sizeof(STL_SCSC_MULTISET)*4);

	if (!bitset_init(&sm_pool, &linkSLsInuse, STL_MAX_SLS)) {
		IB_FATAL_ERROR("_select_scsc_map: No memory for scsc setup, exiting.");
	}

	// Setup SLs in use for use in SCSC Mapping setup
	for (i = 0; i < topop->vfs_ptr->number_of_qos_all; ++i) {
		QosConfig_t *qos = &topop->vfs_ptr->qos_all[i];
		bitset_set(&linkSLsInuse,qos->base_sl);
		if (qos->base_sl != qos->resp_sl)
			bitset_set(&linkSLsInuse, qos->resp_sl);
		if (qos->base_sl != qos->mcast_sl)
			bitset_set(&linkSLsInuse, qos->mcast_sl);
	}

	memset(&scscPlus1, 15, sizeof(scscPlus1));
	memset(&scscNoChg, 15, sizeof(scscNoChg));

	for (sl=0; sl<STL_MAX_SLS; sl++) {
		if (!bitset_test(&linkSLsInuse, sl)) continue;

		firstSC = sm_SLtoSC[sl];
		scscNoChg.SCSCMap[firstSC].SC = firstSC;
		scscPlus1.SCSCMap[firstSC].SC = firstSC;

		for (sc=firstSC+1; sc<STL_MAX_SCS; sc++) {
			if (sm_SCtoSL[sc] != sl) continue;

			scscNoChg.SCSCMap[sc].SC = sc;
			scscPlus1.SCSCMap[sc].SC = sc;
			scscPlus1.SCSCMap[firstSC].SC = sc;
			break;
		}
	}

	// processor -> any, no change
	// CoreLocal -> any, no change
	scsc[block].SCSCMap = scscNoChg;
	bitset_t *links = (mfSwp->Tier == EDGE_TIER) ?
				&mfTop->ProcessorLinks : &mfTop->CoreLocalLinks;

	for (i= bitset_find_first_one(links); i>0;
		 i= bitset_find_next_one(links, i+1)) {
		ingressPortp = sm_get_port(switchp, i);
		if (!sm_valid_port(ingressPortp)) continue;

		needsSet = !ingressPortp->portData->current.scsc ||  sm_config.forceAttributeRewrite;
		if (!needsSet) {
			for (e=1; e<=switchp->nodeInfo.NumPorts; e++) {
				egressMap = sm_lookupPortDataSCSCMap(ingressPortp, e-1, secondary);

				if (!egressMap || memcmp((void *)&scscNoChg, (void *)&egressMap, sizeof(STL_SCSCMAP)) != 0) {
					needsSet = 1;
					break;
				}
			}
		}
		if (needsSet) {
			StlAddPortToPortMask(scsc[block].IngressPortMask, i);
			sendToPorts = 1;
		}
	}
	if (sendToPorts) {
		StlSetAllPortsInPortMask(scsc[block].EgressPortMask, switchp->nodeInfo.NumPorts);
		StlClearPortInPortMask(scsc[block].EgressPortMask, 0);
		block++;
		sendToPorts = 0;
	}

	// EdgeLocal -> processor, no change
	// Global -> CoreLocal, no change
	scsc[block].SCSCMap = scscNoChg;
	links = (mfSwp->Tier == EDGE_TIER) ?
				&mfTop->EdgeLocalLinks : &mfTop->GlobalLinks;

	for (i= bitset_find_first_one(links); i>0;
		 i= bitset_find_next_one(links, i+1)) {

		ingressPortp = sm_get_port(switchp, i);
		if (!sm_valid_port(ingressPortp)) continue;

		needsSet = !ingressPortp->portData->current.scsc ||  sm_config.forceAttributeRewrite;
		if (!needsSet) {
			bitset_t *elinks = (mfSwp->Tier == EDGE_TIER) ?
						&mfTop->ProcessorLinks : &mfTop->CoreLocalLinks;
			for (e= bitset_find_first_one(elinks); e>0;
		 		 e= bitset_find_next_one(elinks, e+1)) {
				egressMap = sm_lookupPortDataSCSCMap(ingressPortp, e-1, secondary);

				if (!egressMap || memcmp((void *)&scscNoChg, (void *)&egressMap, sizeof(STL_SCSCMAP)) != 0) {
					needsSet = 1;
					break;
				}
			}
		}
		if (needsSet) {
			StlAddPortToPortMask(scsc[block].IngressPortMask, i);
			sendToPorts = 1;
		}
	}
	if (sendToPorts) {
		if (mfSwp->Tier == EDGE_TIER)
			memcpy(scsc[block].EgressPortMask, mfTop->ProcessorPortmask, STL_PORT_SELECTMASK_SIZE);
		else
			memcpy(scsc[block].EgressPortMask, mfTop->CoreLocalPortmask, STL_PORT_SELECTMASK_SIZE);

		block++;
		sendToPorts = 0;
	}

	// EdgeLocal -> EdgeLocal, Plus1
	// Global -> Global, Plus1
	scsc[block].SCSCMap = scscPlus1;
	links = (mfSwp->Tier == EDGE_TIER) ?
				&mfTop->EdgeLocalLinks : &mfTop->GlobalLinks;

	for (i= bitset_find_first_one(links); i>0;
		 i= bitset_find_next_one(links, i+1)) {
		ingressPortp = sm_get_port(switchp, i);
		if (!sm_valid_port(ingressPortp)) continue;

		needsSet = !ingressPortp->portData->current.scsc ||  sm_config.forceAttributeRewrite;
		if (!needsSet) {
			for (e= bitset_find_first_one(links); e>0;
		 		 e= bitset_find_next_one(links, e+1)) {
				egressMap = sm_lookupPortDataSCSCMap(ingressPortp, e-1, secondary);
				if (!egressMap || memcmp((void *)&scscPlus1, (void *)&egressMap, sizeof(STL_SCSCMAP)) != 0) {
					needsSet = 1;
					break;
				}
			}
		}
		if (needsSet) {
			StlAddPortToPortMask(scsc[block].IngressPortMask, i);
			sendToPorts = 1;
		}
	}
	if (sendToPorts) {
		if (mfSwp->Tier == EDGE_TIER)
			memcpy(scsc[block].EgressPortMask, mfTop->EdgeLocalPortmask, STL_PORT_SELECTMASK_SIZE);
		else
			memcpy(scsc[block].EgressPortMask, mfTop->GlobalPortmask, STL_PORT_SELECTMASK_SIZE);

		block++;
	}

	if (block == 0 || status != VSTATUS_OK) {
		(void) vs_pool_free(&sm_pool, scsc);
	} else {
		*numBlocks = block;
		*scscmap = scsc;
	}

	bitset_free(&linkSLsInuse);

	return status;
}

/////////////////////////////////////////////////////////////////////////////////////////////////////
//
//	Routing methods / utilities
//
static boolean
_handle_fabric_change(Topology_t *topop, Node_t *oldSwitchp, Node_t *switchp)
{
	IB_LOG_WARN_FMT(__func__, "%s", sm_nodeDescString(switchp));
	return 1;
}

static Status_t
_setup_xft(Topology_t *topop, Node_t *switchp, Node_t *nodep, Port_t *orig_portp, uint8_t *portnos) {
	return VSTATUS_OK;
}

static void
init_hft_sc_mod_lut(HFT_SC_MOD_LUT *scModLutp)
{
	memset(scModLutp, 0, sizeof(HFT_SC_MOD_LUT));

	// LUT flag initial value is zero.  Switch ASIC will set the flag
	// when the situation occurs.

	scModLutp->s.SCModS00Ep00 = 0x00;	/* RW/-S--, POD: 0x0, sc_mod value when s=00 & ep_type=00	*/
	scModLutp->s.SCModS00Ep01 = 0x01;	/* RW/-S--, POD: 0x0, sc_mod value when s=00 & ep_type=01 	*/
	scModLutp->s.SCModS00Ep10 = 0x02;	/* RW/-S--, POD: 0x0, sc_mod value when s=00 & ep_type=10 	*/
	scModLutp->s.SCModS00Ep11 = 0x03;	/* RW/-S--, POD: 0x0, sc_mod value when s=00 & ep_type=11 	*/

	scModLutp->s.SCModS01Ep00 = 0x00;	/* RW/-S--, POD: 0x0, sc_mod value when s=01 & ep_type=00 	*/
	scModLutp->s.SCModS01Ep01 = 0x01;	/* RW/-S--, POD: 0x0, sc_mod value when s=01 & ep_type=01 	*/
	scModLutp->s.SCModS01Ep10 = 0x02;	/* RW/-S--, POD: 0x0, sc_mod value when s=01 & ep_type=10 	*/
	scModLutp->s.SCModS01Ep11 = 0x03;	/* RW/-S--, POD: 0x0, sc_mod value when s=01 & ep_type=11 	*/

	scModLutp->s.SCModS10Ep00 = 0x00;	/* RW/-S--, POD: 0x0, sc_mod value when s=10 & ep_type=00 	*/
	scModLutp->s.SCModS10Ep01 = 0x01;	/* RW/-S--, POD: 0x0, sc_mod value when s=10 & ep_type=01 	*/
	scModLutp->s.SCModS10Ep10 = 0x02;	/* RW/-S--, POD: 0x0, sc_mod value when s=10 & ep_type=10 	*/
	scModLutp->s.SCModS10Ep11 = 0x03;	/* RW/-S--, POD: 0x0, sc_mod value when s=10 & ep_type=11 	*/

	scModLutp->s.SCModS11Ep00 = 0x00;	/* RW/-S--, POD: 0x0, sc_mod value when s=11 & ep_type=00 	*/
	scModLutp->s.SCModS11Ep01 = 0x01;	/* RW/-S--, POD: 0x0, sc_mod value when s=11 & ep_type=01 	*/
	scModLutp->s.SCModS11Ep10 = 0x02;	/* RW/-S--, POD: 0x0, sc_mod value when s=11 & ep_type=10 	*/
	scModLutp->s.SCModS11Ep11 = 0x03;	/* RW/-S--, POD: 0x0, sc_mod value when s=11 & ep_type=11 	*/
}

static Status_t
init_control_hft(Topology_t * topop, Node_t* switchp)
{
	STL_HFT_DATA	*hft;
	Status_t s = VSTATUS_OK;

	if (switchp->hft[STL_HFT_CONTROL_DATA]) {
		return VSTATUS_OK;
	}

	s = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *) &hft);
	if (s!= VSTATUS_OK) return s;
	memset(hft, 0, sizeof(STL_HFT_DATA));

	hft->TableType = STL_HFT_CONTROL_DATA;

	// Applies to all ports
	StlSetAllPortsInPortMask(hft->Ports, switchp->nodeInfo.NumPorts);

	s = vs_pool_alloc(&sm_pool, sizeof(STL_HIERARCHICAL_CONTROL), &hft->Hft.HftPtr);
	if (s!= VSTATUS_OK) {
		vs_pool_free(&sm_pool, (void *)hft);
		return s;
	}

	hft->next = switchp->hft[STL_HFT_CONTROL_DATA];
	switchp->hft[STL_HFT_CONTROL_DATA] = hft;

	memset(hft->Hft.HftPtr, 0, sizeof(STL_HIERARCHICAL_CONTROL));

	hft->Hft.Control->SelectTop = get_oportSelect(&hft->Hft.Control->OportSelectMask) - 1;
	hft->Hft.Control->s.IsOverrideEnabled = topop->routingModule->funcs.override_in_use();

	// VLs 0-1, 2-3, 4-5, 6-7
	hft->Hft.Control->VLLevel[1] = 1;
	hft->Hft.Control->VLLevel[3] = 1;
	hft->Hft.Control->VLLevel[5] = 1;
	hft->Hft.Control->VLLevel[7] = 1;

	// Initialize URT type (u_type) fields and enable any LUT flag
	// to drop packets that produced the flag.
	hft->Hft.Control->URTTypes.s.UtypeUrt0 = 1;
	hft->Hft.Control->URTTypes.s.UtypeUrt1 = 1;
	hft->Hft.Control->URTTypes.s.UtypeUrt2 = 1;
	hft->Hft.Control->URTTypes.s.UtypeUrt3 = 1;
	hft->Hft.Control->URTTypes.s.UtypeUrt4 = 1;
	hft->Hft.Control->URTTypes.s.UtypeUrt5 = 1;
	hft->Hft.Control->URTTypes.s.LutflagPktdropEn = 1;

	// Initialize SC MOD LUTs
	init_hft_sc_mod_lut(&hft->Hft.Control->SCModLUT.SCMod0Lut);
	init_hft_sc_mod_lut(&hft->Hft.Control->SCModLUT.SCMod1Lut);
	init_hft_sc_mod_lut(&hft->Hft.Control->SCModLUT.SCMod2Lut);
	init_hft_sc_mod_lut(&hft->Hft.Control->SCModLUT.SCMod3Lut);

	return VSTATUS_OK;
}

static void
shufflePorts(int *ports, size_t n)
{
	if(n>2 && n != 4) {
		size_t i;
		for (i=0;i<(n-1);i++) {
			size_t j = i + rand() / (RAND_MAX / (n - i) + 1);
			unsigned int t = ports[j];
			ports[j] = ports[i];
			ports[i] = t;
		}
	}
}

static int
getNumRowsMin(int totalRows, int val)
{
	int i, numRows = val/OPORTS_PER_FDB_ENTRY;
	if (val%OPORTS_PER_FDB_ENTRY)
		numRows++;

	if (numRows > totalRows)
		return totalRows;

	// must be a power of 2
	i=0;
	while (numRows > (1<<i)) {
		i++;
	}

	return (1<<i);
}

static int
getNumRowsMax(int totalRows, int val)
{
	int i, numRows;

	numRows = totalRows/val;

	// must be a power of 2
	i=0;
	while (numRows > (1<<i)) {
		i++;
	}

	if (numRows < (1<<i))
		i-=1;

	return (1<<i);
}

static int
getShift(int val)
{
	int shift=0;
	while (val>1) {
		val /= 2;
		shift++;
	}
	return shift;
}

static int
getEntriesPerRow(int portCount, int numRows)
{
	if (portCount < OPORTS_PER_FDB_ENTRY) {
		return portCount;
	}

	if (portCount % 2) {
		// will require shuffling
		return 0;
	}

	if ((portCount >= numRows) && !(portCount % numRows)) {
		// perfect fit
		return portCount / numRows;
	}

	if ((portCount / 2) <= OPORTS_PER_FDB_ENTRY) {
		// just alternate 1/2 entries per row
		return portCount / 2;
	}

	// TBD: finish this
	if (!(portCount  % 4)) {
		if ((portCount / 4) <= OPORTS_PER_FDB_ENTRY) {
			return portCount / 4;
		}
	}

	return 0;
}

static Status_t
allocateOverrideTableControl(MfTopology_t *mfTop, Node_t *switchp)
{
	Status_t		status = VSTATUS_OK;
	MfNode_t		*mfSwp = (MfNode_t *)switchp->routingData;
	STL_HFT_DATA	*hft;

	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *)&hft);
	if (status != VSTATUS_OK) return status;
	memset(hft, 0, sizeof(STL_HFT_DATA));

	hft->TableNum = overrideTable;
	hft->TableType = STL_HFT_TABLE_CONTROL_DATA;

	if (mfSwp->Tier == CORE_TIER) {
		StlSetAllPortsInPortMask(hft->Ports, switchp->nodeInfo.NumPorts);
	} else {
		StlCombinePortMasks(hft->Ports, mfTop->ProcessorPortmask);
	}

	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_TBL_CONTROL), &hft->Hft.HftPtr);
	if (status != VSTATUS_OK) {
		vs_pool_free(&sm_pool, (void *)hft);
		return status;
	}

	hft->next = switchp->hft[STL_HFT_TABLE_CONTROL_DATA];
	switchp->hft[STL_HFT_TABLE_CONTROL_DATA] = hft;

	memset(hft->Hft.HftPtr, 0, sizeof(STL_HFT_TBL_CONTROL));

	// Set top to use entire TCAM
	hft->Hft.TableControl->FDBTop = switchp->switchInfo.HierarchicalFDBCap/OPORTS_PER_FDB_ENTRY-1;
	hft->Hft.TableControl->FDBEntrySize = FDB_ENTRY_8;

	// Switch this up so the same bits not used every switch
	// Setup 2 bits for table select
	int hrShift = mfSwp->GroupSwIdx % MF_HASHRAND_MAX_SHIFT;
	hft->Hft.TableControl->TableSelect.HashRand.Mask = (uint64_t)3 << hrShift;
	hft->Hft.TableControl->TableSelect.HashRand.Shift = hrShift;
	hft->Hft.TableControl->TableSelectAdaptive.HashRand.Mask = (uint64_t)3 << hrShift;
	hft->Hft.TableControl->TableSelectAdaptive.HashRand.Shift = hrShift;

	return VSTATUS_OK;
}

static inline STL_HFT_DATA*
getDirtyOverrideTable(Node_t *switchp, uint8 port)
{
    STL_HFT_DATA *hft;
    for (hft=switchp->dirty.HftOverrides; hft; hft=hft->next) {
        if (StlIsPortInPortMask(hft->Ports, port))
            return hft;
    }
    return NULL;
}

static Status_t
init_override_hft(Topology_t * topop, Node_t* switchp)
{
	MfTopology_t	*mfTop = (MfTopology_t *)topop->routingModule->data;
	MfNode_t		*mfSwp = (MfNode_t *)switchp->routingData;
	STL_HFT_DATA	*hft;
	Status_t		s = VSTATUS_OK;
	uint8       	tableType;
	int				hftOverrideSz;

	if (!topop->routingModule->funcs.override_in_use() ||
		switchp->dirty.HftOverrides)
		return VSTATUS_OK;

	s = allocateOverrideTableControl(mfTop, switchp);
	if (s!= VSTATUS_OK) return s;

	// Setup core local or edge processor overrides
	s = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *) &hft);
	if (s!= VSTATUS_OK) return s;

	memset(hft, 0, sizeof(STL_HFT_DATA));

	if (switchp->switchInfo.CapabilityMask.s.IsBcamOverrideSupported) {
		tableType = STL_HFT_BCAM_OVERRIDE_DATA;
		hftOverrideSz = sizeof(STL_HFT_BCAM_OVERRIDE);
	} else {
		tableType = STL_HFT_OVERRIDE_DATA;
		hftOverrideSz = sizeof(STL_HFT_OVERRIDE);
	}

	hft->TableType = tableType;

	if (mfSwp->Tier == CORE_TIER) {
		StlCombinePortMasks(hft->Ports, mfTop->CoreLocalPortmask);
	} else {
		StlCombinePortMasks(hft->Ports, mfTop->ProcessorPortmask);
	}
	StlAddPortToPortMask(hft->Ports, 0);

	s = vs_pool_alloc(&sm_pool, hftOverrideSz*switchp->switchInfo.HierarchicalOverrideCap, &hft->Hft.HftPtr);
	if (s!= VSTATUS_OK) {
		vs_pool_free(&sm_pool, (void *)hft);
		return s;
	}

	switchp->dirty.HftOverrides = hft;

	memset(hft->Hft.HftPtr, 0, hftOverrideSz*switchp->switchInfo.HierarchicalOverrideCap);

	if (mfSwp->Tier == EDGE_TIER)
		return VSTATUS_OK;

	// Setup core global overrides
	s = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *) &hft);
	if (s!= VSTATUS_OK) return s;

	memset(hft, 0, sizeof(STL_HFT_DATA));
	hft->TableType = tableType;

	StlCombinePortMasks(hft->Ports, mfTop->GlobalPortmask);

	s = vs_pool_alloc(&sm_pool, hftOverrideSz*switchp->switchInfo.HierarchicalOverrideCap, &hft->Hft.HftPtr);
	if (s!= VSTATUS_OK) {
		vs_pool_free(&sm_pool, (void *)hft);
		return s;
	}

	hft->next = switchp->dirty.HftOverrides;
	switchp->dirty.HftOverrides = hft;

	memset(hft->Hft.HftPtr, 0, hftOverrideSz*switchp->switchInfo.HierarchicalOverrideCap);

	return VSTATUS_OK;
}

static int
selectLocalMin(Topology_t *topop, Node_t *switchp, Node_t *toSwitchp, int* directConnect, int *oports)
{
	MfTopology_t	*mfTop = (MfTopology_t *)topop->routingModule->data;
	MfNode_t		*mfSwp = (MfNode_t *)switchp->routingData;
	MfNode_t		*mfToSwp = (MfNode_t *)toSwitchp->routingData;
	int				i, j, k, p, numPorts = 0;
	Node_t			*nextSwitchp;
	Port_t			*portp;
	uint16_t		bestCost = 0xffff;
	bitset_t		*localLinks;

	*directConnect = 0;

	i = switchp->swIdx;
	j = toSwitchp->swIdx;
	if (i==j)
		return 0;

	bestCost = topop->cost[Index(i,j)];
	localLinks = (mfSwp->Tier == CORE_TIER) ?
							&mfTop->CoreLocalLinks :
							&mfTop->EdgeLocalLinks;

	for (p= bitset_find_first_one(localLinks); p>0;
		 p= bitset_find_next_one(localLinks, p+1)) {

		// Filter out I/O uplinks from compute routes
		if (sm_config.mfRouting.ioGroups &&
			isComputeSwitch(mfSwp) && (mfSwp->Tier == EDGE_TIER) && (mfToSwp->Tier != CORE_TIER) &&
			bitset_test(&mfSwp->PartitionLinks[mfTop->IOPartition],p)) 
			continue;

		portp = sm_get_port(switchp, p);
		if (!sm_valid_port(portp) || portp->state <= IB_PORT_DOWN)
			continue;

		nextSwitchp = sm_find_node(topop, portp->nodeno);
		if (nextSwitchp == NULL)
			continue;

		if (nextSwitchp->nodeInfo.NodeType != NI_TYPE_SWITCH)
			continue;

		if (nextSwitchp == toSwitchp)
			*directConnect = 1;

		k = nextSwitchp->swIdx;
		if (i == k) continue; // avoid loopback links

		if (topop->cost[Index(i, k)] + topop->cost[Index(k, j)] == bestCost) {
			oports[numPorts]= p;
			numPorts++;
		}
	}
	return numPorts;
}

/////////////////////////////////////////////////////////////////////////////////////////////////////
//
//	Routing methods / overrides
//
static inline STL_HFT_DATA*
getHierTable(Node_t *switchp, uint8 port, int selection)
{
    STL_HFT_DATA *hft;
    for (hft=switchp->hft[selection]; hft; hft=hft->next) {
        if (StlIsPortInPortMask(hft->Ports, port))
            return hft;
    }
    return NULL;
}

static int
getOverrideEntry(Node_t* switchp, int portIndex, STL_MATCH_DATA* mask, STL_MATCH_DATA* compare, int selection)
{
	STL_HFT_DATA* currentOverride = getHierTable(switchp, portIndex, selection);
	int entry, newEntry = -1;

	if (currentOverride) {
		for (entry=0; entry < switchp->switchInfo.HierarchicalOverrideCap; entry++) {
			if (!currentOverride->Hft.Overrides[entry].s.Valid) {
				if (newEntry < 0 && (currentOverride->Hft.Overrides[entry].Mode == HFT_OVERRIDE_REPLACE_NONE)) {
					// current entry not in use, flag as available
					newEntry = entry;
				}
				continue;
			}

			if (selection == STL_HFT_BCAM_OVERRIDE_DATA) {
				if ((memcmp(&currentOverride->BcamOverridesMask, mask, sizeof(STL_MATCH_DATA)) == 0)) {
					return entry;
				}
			} else {
				if ((memcmp(&currentOverride->Hft.Overrides[entry].Mask, mask, sizeof(STL_MATCH_DATA)) == 0) &&
					(memcmp(&currentOverride->Hft.Overrides[entry].Compare, compare, sizeof(STL_MATCH_DATA)) == 0)) {
					return entry;
				}
			}
		}
	}
	return newEntry;
}

static int
getOverrideEntryEnd(Node_t* switchp, int portIndex, STL_MATCH_DATA* mask, STL_MATCH_DATA* compare, int selection)
{
	STL_HFT_DATA* currentOverride = getHierTable(switchp, portIndex, selection);
	int entry, newEntry = -1;
	if (currentOverride) {
		for (entry=switchp->switchInfo.HierarchicalOverrideCap-1; entry >=0; entry--) {
			if (!currentOverride->Hft.Overrides[entry].s.Valid) {
				if (newEntry < 0 && (currentOverride->Hft.Overrides[entry].Mode == HFT_OVERRIDE_REPLACE_NONE)) {
					// current entry not in use, flag as available
					newEntry = entry;
				}
				continue;
			}

			if (selection == STL_HFT_BCAM_OVERRIDE_DATA) {
				if ((memcmp(&currentOverride->BcamOverridesMask, mask, sizeof(STL_MATCH_DATA)) == 0)) {
					return entry;
				}
			} else {
				if ((memcmp(&currentOverride->Hft.Overrides[entry].Mask, mask, sizeof(STL_MATCH_DATA)) == 0) &&
					(memcmp(&currentOverride->Hft.Overrides[entry].Compare, compare, sizeof(STL_MATCH_DATA)) == 0)) {
					return entry;
				}
			}
		}
	}
	return newEntry;
}

/////////////////////////////////////////////////////////////////////////////////////////////////////
//
//	Local Routing Table
//
//		Generate the Local table - local routes to HFIs and cport.
//
static Status_t
allocateLocalTableControl(MfTopology_t * mfTop, Node_t *switchp, int numRows)
{
	Status_t		status = VSTATUS_OK;
	MfNode_t		*mfSwp = (MfNode_t *)switchp->routingData;
	STL_HFT_DATA	*hft;
	Select32_t		tsel1, tsel2, osel1;

	memset(&tsel1, 0, sizeof(tsel1));
	if (mfSwp->Tier == EDGE_TIER) {
		// sel1 = (sw Mask) >> (node bits - (numRows-1))
		tsel1.Mask = mfTop->SwitchMask;
		tsel1.Shift = mfTop->SwitchShift - (getShift(numRows));
	}

	// Row among n rows:
	// tsel2 = node >> 3
	memset(&tsel2, 0, sizeof(tsel2));
	tsel2.Mask = mfTop->HFIMask;
	tsel2.Shift = 3 + sm_config.lmc;

	// entry in row = node & 7
	memset(&osel1, 0, sizeof(osel1));
	osel1.Mask = mfTop->HFIMask & (7 << sm_config.lmc);
	osel1.Shift = sm_config.lmc;

	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *)&hft);
	if (status != VSTATUS_OK) return status;
	memset(hft, 0, sizeof(STL_HFT_DATA));

	hft->TableNum = localTable;
	hft->TableType = STL_HFT_TABLE_CONTROL_DATA;

	StlSetAllPortsInPortMask(hft->Ports, switchp->nodeInfo.NumPorts);

	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_TBL_CONTROL), &hft->Hft.HftPtr);
	if (status != VSTATUS_OK) {
		vs_pool_free(&sm_pool, (void *)hft);
		return status;
	}

	hft->next = switchp->hft[STL_HFT_TABLE_CONTROL_DATA];
	switchp->hft[STL_HFT_TABLE_CONTROL_DATA] = hft;

	memset(hft->Hft.HftPtr, 0, sizeof(STL_HFT_TBL_CONTROL));

	if (mfSwp->Tier == CORE_TIER) {
		hft->Hft.TableControl->FDBTop = numRows-1;
	} else {
		hft->Hft.TableControl->FDBTop = switchesPerGroup(mfSwp)*numRows-1;
	}

	hft->Hft.TableControl->FDBEntrySize = FDB_ENTRY_1;

	hft->Hft.TableControl->TableSelect.DSelect1 = tsel1;
	hft->Hft.TableControl->TableSelect.DSelect2 = tsel2;
	hft->Hft.TableControl->TableSelectAdaptive = hft->Hft.TableControl->TableSelect;

	hft->Hft.TableControl->OportSelect.DSelect1 = osel1;
	hft->Hft.TableControl->OportSelectAdaptive = hft->Hft.TableControl->OportSelect;

	hft->Hft.TableControl->AtTargetMask = mfTop->GroupMask | mfTop->SwitchMask;
	hft->Hft.TableControl->AtTargetCompare = (mfSwp->Group << mfTop->GroupShift) | (mfSwp->GroupSwIdx << mfTop->SwitchShift);

	return VSTATUS_OK;
}

static Status_t
generateLocal(Topology_t * topop, Node_t *switchp)
{
	MfTopology_t	*mfTop = (MfTopology_t *)topop->routingModule->data;
	MfNode_t		*mfSwp = (MfNode_t *)switchp->routingData;
	static int		printFirst = 1;
	Status_t		status = VSTATUS_OK;
	Node_t			*toSwitchp;
	STL_HFT_DATA	*hft;
	int				p, portIndex;
	uint16_t		address, oportEntry;
	int				portGroup[256];

	// determine minimal number of rows for switch processor ports and cport.
	int numRows = getNumRowsMin(switchp->switchInfo.HierarchicalFDBCap/OPORTS_PER_FDB_ENTRY,
								nodesPerSwitch(mfSwp)+1);
	//
	// Setup control table
	//
	status = allocateLocalTableControl(mfTop, switchp, numRows);
	if (status != VSTATUS_OK) {
		return status;
	}

	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *)&hft);
	if (status != VSTATUS_OK) return status;

	memset(hft, 0, sizeof(STL_HFT_DATA));

	hft->TableNum = localTable;
	hft->EntrySize = FDB_ENTRY_1;
	hft->TableType = STL_HFT_ROUTE_DATA;
	StlSetAllPortsInPortMask(hft->Ports, switchp->nodeInfo.NumPorts);

	if (mfSwp->Tier == CORE_TIER) {
		hft->TableSize = STL_HFT_BLOCKS(numRows*OPORTS_PER_FDB_ENTRY, OPORTS_PER_BLOCK) * OPORTS_PER_BLOCK;
	} else {
		hft->TableSize = STL_HFT_BLOCKS(switchesPerGroup(mfSwp)*numRows*OPORTS_PER_FDB_ENTRY, OPORTS_PER_BLOCK) * OPORTS_PER_BLOCK;
	}

	status = vs_pool_alloc(&sm_pool, hft->TableSize, &hft->Hft.HftPtr);
	if (status != VSTATUS_OK) {
		vs_pool_free(&sm_pool, (void *)hft);
		return status;
	}

	hft->next = switchp->hft[STL_HFT_ROUTE_DATA];
	switchp->hft[STL_HFT_ROUTE_DATA] = hft;

	memset(hft->Hft.Routes, 0x7f, hft->TableSize);

	// Add local routes for this switch
	int localStart = (mfSwp->Tier == CORE_TIER) ? 0 :
						mfSwp->GroupSwIdx*numRows;
	// Add local cport
	portIndex = getMappedPort(mfTop, 0);
	address = localStart + portIndex/OPORTS_PER_FDB_ENTRY;
	oportEntry = (address%OPORTS_PER_FDB_ENTRY)*OPORTS_PER_FDB_ENTRY+portIndex%OPORTS_PER_FDB_ENTRY;
	hft->Hft.Routes[address/OPORTS_PER_FDB_ENTRY].Oports[oportEntry].s.PortNum = 0;

	if (mfSwp->Tier == CORE_TIER)
		return VSTATUS_OK;

	for (p= bitset_find_first_one(&mfTop->ProcessorLinks); p>=0;
		 p= bitset_find_next_one(&mfTop->ProcessorLinks, p+1)) {
		// group offset + port within the <numRows> rows
		Port_t *portp = sm_get_port(switchp, p);
		if (!sm_valid_port(portp)) continue;
		Port_t *neighbor_portp=sm_find_port(topop, portp->nodeno, portp->portno);
		if (!sm_valid_port(neighbor_portp)) continue;
		portIndex = neighbor_portp->portData->lid & mfTop->HFIMask;
		address = localStart + portIndex/OPORTS_PER_FDB_ENTRY;

		// local destination, processor ports
		oportEntry = (address%OPORTS_PER_FDB_ENTRY)*OPORTS_PER_FDB_ENTRY+portIndex%OPORTS_PER_FDB_ENTRY;
		hft->Hft.Routes[address/OPORTS_PER_FDB_ENTRY].Oports[oportEntry].s.PortNum = p;
	}

	// Use local table to route cport traffic within group
	for_all_group_switches(mfTop, toSwitchp, mfSwp->Group) {
		MfNode_t *toMfSwp = (MfNode_t *)toSwitchp->routingData;
		int direct;
		int portCount;

		if ((portCount = selectLocalMin(topop, switchp, toSwitchp, &direct, portGroup)) == 0)
			continue;

		// Add cport route
		portIndex = getMappedPort(mfTop, 0);
		address = toMfSwp->GroupSwIdx*numRows+portIndex/OPORTS_PER_FDB_ENTRY;
		oportEntry = (address%OPORTS_PER_FDB_ENTRY)*OPORTS_PER_FDB_ENTRY+portIndex%OPORTS_PER_FDB_ENTRY;
		hft->Hft.Routes[address/OPORTS_PER_FDB_ENTRY].Oports[oportEntry].s.Xbit = 1;
		hft->Hft.Routes[address/OPORTS_PER_FDB_ENTRY].Oports[oportEntry].s.PortNum = portGroup[0];
	}

	if (sm_config.mfRouting.debug && printFirst) {
		char buf[256];
		FormatStlPortMask(buf, hft->Ports, switchp->nodeInfo.NumPorts+1, 256);
		FILE *local_file;
		if ((local_file = fopen("/var/log/local.txt","w"))) {
			fprintf(local_file, "%u,%u,%s: table %d", mfSwp->Group, mfSwp->GroupSwIdx, buf, hft->TableNum);
			debug_print_hft(local_file, hft);
			fclose(local_file);
		}
		printFirst = 0;
	}

	return status;
}

/////////////////////////////////////////////////////////////////////////////////////////////////////
//
//	Local Minimal Routing
//
static Status_t
addAllUpOverrides(Topology_t * topop, Node_t* switchp, MfNode_t* mfDstSwp, int port, int portCount, int* portGroup)
{
	MfTopology_t	*mfTop = (MfTopology_t *)topop->routingModule->data;
	STL_HFT_DATA	*hftOverride;
	Status_t		s=VSTATUS_OK;
	STL_MATCH_DATA	mask;
	STL_MATCH_DATA	compare;

	if (!switchp->dirty.HftOverrides &&
		(s=init_override_hft(topop, switchp)) != VSTATUS_OK) {
		return s;
	}

	hftOverride = getDirtyOverrideTable(switchp, port);
	if (!hftOverride) {
		IB_LOG_INFINI_INFO_FMT(__func__,"Switch %s no override table", sm_nodeDescString(switchp));
		return VSTATUS_BAD;
	}

	memset(&mask, 0, sizeof(STL_MATCH_DATA));
	memset(&compare, 0, sizeof(STL_MATCH_DATA));
	mask.DLID = mfTop->GroupMask | mfTop->SwitchMask;

	compare.DLID = (mfDstSwp->Group<<mfTop->GroupShift) | (mfDstSwp->GroupSwIdx<<mfTop->SwitchShift);
	
	int selection = (switchp->switchInfo.CapabilityMask.s.IsBcamOverrideSupported) ? STL_HFT_BCAM_OVERRIDE_DATA : STL_HFT_OVERRIDE_DATA;

	int overrideIndex = getOverrideEntry(switchp, port, &mask, &compare, selection);

	if (overrideIndex < 0) {
		// in trouble
		IB_LOG_INFINI_INFO_FMT(__func__,"Switch %s override is full", sm_nodeDescString(switchp));
		return VSTATUS_BAD;
	}

	// Check current route data
	if (selection == STL_HFT_BCAM_OVERRIDE_DATA) {
		memset(&hftOverride->Hft.BcamOverrides[hftOverride->TableSize].RouteData, 0, sizeof(STL_HFT_BLK));
	} else {
		memset(&hftOverride->Hft.Overrides[hftOverride->TableSize].RouteData, 0, sizeof(STL_HFT_BLK));
	}

	int numRows = switchp->switchInfo.HierarchicalFDBCap/OPORTS_PER_FDB_ENTRY/switchp->switchInfo.HierarchicalOverrideCap;
	int nextPort = 0;
	int entry, address;

	for (address=0; address<numRows; address++) {
		for (entry=0; entry<OPORTS_PER_FDB_ENTRY; entry++) {
			if (nextPort == 0)
				shufflePorts(portGroup, portCount);

			hftOverride->Hft.Overrides[hftOverride->TableSize].RouteData.Oports[(address*OPORTS_PER_FDB_ENTRY+entry)%64].s.PortNum = portGroup[nextPort];

			nextPort++;
			if (nextPort == portCount)
				nextPort = 0;
		}
	}

	STL_HFT_DATA* currentOverride = getHierTable(switchp, port, selection);
	if (!currentOverride) {
		IB_LOG_INFINI_INFO_FMT(__func__,"Switch %s override is bad", sm_nodeDescString(switchp));
		return VSTATUS_BAD;
	}

	if (selection == STL_HFT_BCAM_OVERRIDE_DATA){
		if (!currentOverride->Hft.BcamOverrides[overrideIndex].s.Valid ||
			memcmp((void *)&currentOverride->Hft.BcamOverrides[overrideIndex].RouteData,
					(void *)&hftOverride->Hft.BcamOverrides[hftOverride->TableSize].RouteData,
					numRows*OPORTS_PER_FDB_ENTRY) != 0) {

			hftOverride->Hft.BcamOverrides[hftOverride->TableSize].Index = overrideIndex;
			hftOverride->Hft.BcamOverrides[hftOverride->TableSize].s.Valid = 1;
			hftOverride->Hft.BcamOverrides[hftOverride->TableSize].Mode = HFT_OVERRIDE_REPLACE_MIN;
			hftOverride->BcamOverridesMask = mask;
			hftOverride->TableSize++;

			if (!currentOverride->Hft.BcamOverrides[overrideIndex].s.Valid) {
				// use mode to track which entries are dirty
				currentOverride->Hft.BcamOverrides[overrideIndex].Mode = HFT_OVERRIDE_REPLACE_MIN;
			}
		}
	} else {
		if (!currentOverride->Hft.Overrides[overrideIndex].s.Valid ||
			memcmp((void *)&currentOverride->Hft.Overrides[overrideIndex].RouteData,
					(void *)&hftOverride->Hft.Overrides[hftOverride->TableSize].RouteData,
					numRows*OPORTS_PER_FDB_ENTRY) != 0) {

			hftOverride->Hft.Overrides[hftOverride->TableSize].Index = overrideIndex;
			hftOverride->Hft.Overrides[hftOverride->TableSize].s.Valid = 1;
			hftOverride->Hft.Overrides[hftOverride->TableSize].Mode = HFT_OVERRIDE_REPLACE_MIN;
			hftOverride->Hft.Overrides[hftOverride->TableSize].Mask = mask;
			hftOverride->Hft.Overrides[hftOverride->TableSize].Compare = compare;
			hftOverride->TableSize++;

			if (!currentOverride->Hft.Overrides[overrideIndex].s.Valid) {
				// use mode to track which entries are dirty
				currentOverride->Hft.Overrides[overrideIndex].Mode = HFT_OVERRIDE_REPLACE_MIN;
			}
		}
	}

	if (sm_config.sm_debug_routing)
		IB_LOG_INFINI_INFO_FMT(__func__,"Switch %s all up override to switch %s DLID 0x%x, entry %d",
				sm_nodeDescString(switchp), sm_nodeDescString(mfDstSwp->switchp), compare.DLID, overrideIndex);

	return s;
}

static Status_t
allocateLocalMinTableControl(MfTopology_t * mfTop, Node_t *switchp, int numRows)
{
	Status_t		status = VSTATUS_OK;
	MfNode_t		*mfSwp = (MfNode_t *)switchp->routingData;
	STL_HFT_DATA	*hft;

	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *)&hft);
	if (status != VSTATUS_OK) return status;
	memset(hft, 0, sizeof(STL_HFT_DATA));

	hft->TableNum = localMinTable;
	hft->TableType = STL_HFT_TABLE_CONTROL_DATA;

	if (mfSwp->Tier == EDGE_TIER) {
		StlCombinePortMasks(hft->Ports, mfTop->EdgeLocalPortmask);
	} else {
		StlSetAllPortsInPortMask(hft->Ports, switchp->nodeInfo.NumPorts);
	}

	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_TBL_CONTROL), &hft->Hft.HftPtr);
	if (status != VSTATUS_OK) {
		vs_pool_free(&sm_pool, (void *)hft);
		return status;
	}

	hft->next = switchp->hft[STL_HFT_TABLE_CONTROL_DATA];
	switchp->hft[STL_HFT_TABLE_CONTROL_DATA] = hft;

	memset(hft->Hft.HftPtr, 0, sizeof(STL_HFT_TBL_CONTROL));

	hft->Hft.TableControl->FDBTop = switchesPerGroup(mfSwp)*numRows-1;
	hft->Hft.TableControl->FDBEntrySize = FDB_ENTRY_NONE;

	hft->Hft.TableControl->TableSelect.DSelect1.Mask =  mfTop->SwitchMask;
	hft->Hft.TableControl->TableSelect.DSelect1.Shift =  mfTop->SwitchShift - getShift(numRows);
	hft->Hft.TableControl->TableSelect.HashRand.Mask = (uint64_t)numRows-1;
	hft->Hft.TableControl->TableSelectAdaptive = hft->Hft.TableControl->TableSelect;

	// Switch this up so the same bits not used every switch
	int hrShift = mfSwp->GroupSwIdx % MF_HASHRAND_MAX_SHIFT;
	hft->Hft.TableControl->OportSelect.HashRand.Mask = (uint64_t)0x3f << hrShift;
	hft->Hft.TableControl->OportSelect.HashRand.Shift = hrShift;
	hft->Hft.TableControl->OportSelectAdaptive.HashRand.Mask = (uint64_t)0x3f << hrShift;
	hft->Hft.TableControl->OportSelectAdaptive.HashRand.Shift = hrShift;

	hft->Hft.TableControl->OportSelect.HashRand.Mask = (uint64_t)0x3f;
	hft->Hft.TableControl->OportSelectAdaptive.HashRand.Mask = (uint64_t)0x3f;

	hft->Hft.TableControl->AtTargetMask = mfTop->GroupMask;
	hft->Hft.TableControl->AtTargetCompare = mfSwp->Group<<mfTop->GroupShift;

	return VSTATUS_OK;
}

// Local Minimal all uplinks at edge tier.
static Status_t
allocateLocalMinAllUpTableControl(MfTopology_t * mfTop, Node_t *switchp)
{
	Status_t		status = VSTATUS_OK;
	MfNode_t		*mfSwp = (MfNode_t *)switchp->routingData;
	STL_HFT_DATA	*hft;

	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *) &hft);
	if (status != VSTATUS_OK) return status;
	memset(hft, 0, sizeof(STL_HFT_DATA));

	StlCombinePortMasks(hft->Ports, mfTop->ProcessorPortmask);
	StlAddPortToPortMask(hft->Ports, 0);

	hft->TableType = STL_HFT_TABLE_CONTROL_DATA;
	hft->TableNum = localMinTable;

	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_TBL_CONTROL), &hft->Hft.HftPtr);
	if (status != VSTATUS_OK) {
		vs_pool_free(&sm_pool, (void *)hft);
		return status;
	}

	hft->next = switchp->hft[STL_HFT_TABLE_CONTROL_DATA];
	switchp->hft[STL_HFT_TABLE_CONTROL_DATA] = hft;

	memset(hft->Hft.HftPtr, 0, sizeof(STL_HFT_TBL_CONTROL));

	hft->Hft.TableControl->FDBTop = switchp->switchInfo.HierarchicalFDBCap/
									sm_config.mfRouting.routeTableFactor/OPORTS_PER_FDB_ENTRY-1;
	hft->Hft.TableControl->FDBEntrySize = FDB_ENTRY_8;
	hft->Hft.TableControl->TableSelect.HashRand.Mask = hft->Hft.TableControl->FDBTop;
	hft->Hft.TableControl->TableSelectAdaptive.HashRand.Mask = hft->Hft.TableControl->FDBTop;

	// Switch this up so the same bits not used every switch
	int hrShift = mfSwp->GroupSwIdx % MF_HASHRAND_MAX_SHIFT;
	hft->Hft.TableControl->OportSelect.HashRand.Mask = (uint64_t)0x3f << hrShift;
	hft->Hft.TableControl->OportSelect.HashRand.Shift = hrShift;
	hft->Hft.TableControl->OportSelectAdaptive.HashRand.Mask = (uint64_t)0x3f << hrShift;
	hft->Hft.TableControl->OportSelectAdaptive.HashRand.Shift = hrShift;

	hft->Hft.TableControl->AtTargetMask = mfTop->GroupMask;
	hft->Hft.TableControl->AtTargetCompare = mfSwp->Group<<mfTop->GroupShift;

	return VSTATUS_OK;
}

static Status_t
generateLocalMinAllUplinks(Topology_t * topop, Node_t *switchp)
{
	MfTopology_t	*mfTop = (MfTopology_t *)topop->routingModule->data;
	MfNode_t		*mfSwp = (MfNode_t *)switchp->routingData;
	static int		printFirst = 1;
	Status_t		status = VSTATUS_OK;
	Port_t			*portp;
	int				address, nextPort, p, i;
	int				portGroup[256];
	int				portCount=0;
	STL_HFT_DATA	*hft;

	if (mfSwp->Tier != EDGE_TIER) {
		return status;
	}

	//
	// Setup control table
	//
	status = allocateLocalMinAllUpTableControl(mfTop, switchp);
	if (status != VSTATUS_OK) {
		return status;
	}

	//
	// Setup route table
	//
	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *) &hft);
	if (status != VSTATUS_OK) return status;
	memset(hft, 0, sizeof(STL_HFT_DATA));

	StlCombinePortMasks(hft->Ports, mfTop->ProcessorPortmask);
	StlAddPortToPortMask(hft->Ports, 0);

	hft->TableType = STL_HFT_ROUTE_DATA;
	hft->TableNum = localMinTable;
	hft->TableSize = switchp->switchInfo.HierarchicalFDBCap/sm_config.mfRouting.routeTableFactor;
	hft->EntrySize = FDB_ENTRY_8;

	status = vs_pool_alloc(&sm_pool, hft->TableSize, &hft->Hft.HftPtr);
	if (status != VSTATUS_OK) {
		vs_pool_free(&sm_pool, (void *)hft);
		return status;
	}
	hft->next = switchp->hft[STL_HFT_ROUTE_DATA];
	switchp->hft[STL_HFT_ROUTE_DATA] = hft;

	memset(hft->Hft.HftPtr, 0x7f, hft->TableSize);

	portCount = 0;
	bitset_t *uplinks = &mfTop->EdgeLocalLinks;

	for (p= bitset_find_first_one(uplinks); p>0;
		 p= bitset_find_next_one(uplinks, p+1)) {

		// Filter I/O uplinks from compute routes
		if (sm_config.mfRouting.ioGroups &&
			isComputeSwitch(mfSwp) &&
			bitset_test(&mfSwp->PartitionLinks[mfTop->IOPartition], p)) continue;

		portp = sm_get_port(switchp, p);
		if (!sm_valid_port(portp) || portp->state <= IB_PORT_DOWN) continue;
		portGroup[portCount] = p;
		portCount++;
	}

	if (!portCount)
		return status;

	nextPort = 0;
	for (address=0; address<(hft->TableSize/OPORTS_PER_FDB_ENTRY); address++) {
		for (i=0; i<OPORTS_PER_FDB_ENTRY; i++) {
			if (nextPort == 0)
				shufflePorts(portGroup, portCount);

			hft->Hft.Routes[address/OPORTS_PER_FDB_ENTRY].Oports[(address*OPORTS_PER_FDB_ENTRY+i)%64].s.PortNum = portGroup[nextPort];

			nextPort++;
			if (nextPort == portCount)
				nextPort = 0;
		}
	}

	if (sm_config.mfRouting.debug && printFirst) {
		char buf[256];
		FormatStlPortMask(buf, hft->Ports, switchp->nodeInfo.NumPorts+1, 256);
		FILE *local_all_file;
		if ((local_all_file = fopen("/var/log/local_all.txt","w"))) {
			fprintf(local_all_file, "%u,%u,%s: table %d", mfSwp->Group, mfSwp->GroupSwIdx, buf, hft->TableNum);
			debug_print_hft(local_all_file, hft);
			fclose(local_all_file);
			printFirst = 0;
		}
	}

	return status;
}

//
//  Generate the local minimal tables.
//
static Status_t
generateLocalMin(Topology_t * topop, Node_t *switchp)
{
	MfTopology_t	*mfTop = (MfTopology_t *)topop->routingModule->data;
	MfNode_t		*mfSwp = (MfNode_t *)switchp->routingData;
	static int		printFirst = 1;
	Status_t		status = VSTATUS_OK;
	Node_t			*toSwitchp;
	STL_HFT_DATA	*hft;
	int				address, entry;
	int				portGroup[256];
	int				portCount=0;

	if (mfSwp->Tier == EDGE_TIER) {
		generateLocalMinAllUplinks(topop, switchp);
	}

	// determine minimum number of rows available for each switch in the group.
	// TBD - verify numRows is a power of two
	int numRows = getNumRowsMin(switchp->switchInfo.HierarchicalFDBCap/OPORTS_PER_FDB_ENTRY,
								switchesPerGroup(mfSwp));

	//
	// Setup control table
	//
	status = allocateLocalMinTableControl(mfTop, switchp, numRows);
	if (status != VSTATUS_OK) {
		return status;
	}

	//
	// Setup routing table
	//
	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *)&hft);
	if (status != VSTATUS_OK) return status;

	memset(hft, 0, sizeof(STL_HFT_DATA));

	hft->TableNum = localMinTable;
	hft->EntrySize = FDB_ENTRY_NONE;
	hft->TableType = STL_HFT_ROUTE_DATA;

	if (mfSwp->Tier == EDGE_TIER) {
		StlCombinePortMasks(hft->Ports, mfTop->EdgeLocalPortmask);
	} else {
		StlSetAllPortsInPortMask(hft->Ports, switchp->nodeInfo.NumPorts);
	}

	hft->TableSize = STL_HFT_BLOCKS(switchesPerGroup(mfSwp)*numRows*OPORTS_PER_FDB_ENTRY, OPORTS_PER_BLOCK) * OPORTS_PER_BLOCK;

	status = vs_pool_alloc(&sm_pool, hft->TableSize, &hft->Hft.HftPtr);
	if (status != VSTATUS_OK) {
		vs_pool_free(&sm_pool, (void *)hft);
		return status;
	}

	hft->next = switchp->hft[STL_HFT_ROUTE_DATA];
	switchp->hft[STL_HFT_ROUTE_DATA] = hft;

	memset(hft->Hft.Routes, 0x7f, hft->TableSize);

	for_all_group_switches(mfTop, toSwitchp, mfSwp->Group) {
		if (switchp == toSwitchp) continue;

		int direct;
		if ((portCount = selectLocalMin(topop, switchp, toSwitchp, &direct, portGroup)) == 0)
			continue;

		if (mfSwp->Tier == EDGE_TIER) {
			// handle overrides to dest switches with not reachable by all uplinks
			// TBD: can move local cport overrides into this
			MfNode_t *mfToSwp = (MfNode_t *)toSwitchp->routingData;
			if (mfToSwp->NotConnAllNextTier && mfToSwp->Tier == EDGE_TIER) {
				addAllUpOverrides(topop, switchp, mfToSwp, bitset_find_first_one(&mfTop->ProcessorLinks), portCount, portGroup);
			}
		}

		int startAddress = ((MfNode_t*)toSwitchp->routingData)->GroupSwIdx*numRows;
		int entriesPerRow = getEntriesPerRow(portCount, numRows);
		int nextPort = 0;

		for (address=startAddress; address<startAddress+numRows; address++) {
			for (entry=0; entry<(entriesPerRow ? entriesPerRow : OPORTS_PER_FDB_ENTRY); entry++) {
				if (!entriesPerRow && nextPort == 0)
					shufflePorts(portGroup, portCount);

				hft->Hft.Routes[address/OPORTS_PER_FDB_ENTRY].Oports[(address*OPORTS_PER_FDB_ENTRY+entry)%64].s.PortNum = portGroup[nextPort];

				nextPort++;
				if (nextPort == portCount)
					nextPort = 0;
			}
		}
	}

	if (sm_config.mfRouting.debug && printFirst) {
		char buf[256];
		FormatStlPortMask(buf, hft->Ports, switchp->nodeInfo.NumPorts+1, 256);
		FILE *local_min_file;
		if ((local_min_file = fopen("/var/log/local_min.txt","w"))) {
			fprintf(local_min_file, "%u,%u,%s: table %d", mfSwp->Group, mfSwp->GroupSwIdx, buf, hft->TableNum);
			debug_print_hft(local_min_file, hft);
			fclose(local_min_file);
		}
		printFirst = 0;
	}

	return VSTATUS_OK;
}

/////////////////////////////////////////////////////////////////////////////////////////////////////
//
//	Global Non-minimal Routing Methods
//
static Status_t
allocateGlobalNMinTableControl(MfTopology_t * mfTop, Node_t *switchp)
{
	Status_t		status = VSTATUS_OK;
	MfNode_t		*mfSwp = (MfNode_t *)switchp->routingData;
	STL_HFT_DATA	*hft;

	// setup processor port hft table
	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *)&hft);
	if (status != VSTATUS_OK) return status;
	memset(hft, 0, sizeof(STL_HFT_DATA));

	hft->TableNum = globalNonMinTable;
	hft->TableType = STL_HFT_TABLE_CONTROL_DATA;

	if (mfSwp->Tier == CORE_TIER)
		StlCombinePortMasks(hft->Ports, mfTop->CoreLocalPortmask);
	else
		StlCombinePortMasks(hft->Ports, mfTop->ProcessorPortmask);

	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_TBL_CONTROL), &hft->Hft.HftPtr);
	if (status != VSTATUS_OK) {
		vs_pool_free(&sm_pool, (void *)hft);
		return status;
	}

	hft->next = switchp->hft[STL_HFT_TABLE_CONTROL_DATA];
	switchp->hft[STL_HFT_TABLE_CONTROL_DATA] = hft;

	memset(hft->Hft.HftPtr, 0, sizeof(STL_HFT_TBL_CONTROL));

	if (isComputeSwitch(mfSwp) || mfSwp->NumPartitions == 1) {
		hft->Hft.TableControl->FDBTop = switchp->switchInfo.HierarchicalFDBCap/
						sm_config.mfRouting.routeTableFactor/OPORTS_PER_FDB_ENTRY-1;
		hft->Hft.TableControl->FDBEntrySize = FDB_ENTRY_8;
		// Deterministic setup to hash over entire table
		hft->Hft.TableControl->TableSelect.HashRand.Mask = hft->Hft.TableControl->FDBTop;
		// Adaptive setup to take random entry over entire table
		hft->Hft.TableControl->TableSelectAdaptive.HashRand.Mask = hft->Hft.TableControl->FDBTop;

		// Switch this up so the same bits not used every switch
		int hrShift = mfSwp->GroupSwIdx % MF_HASHRAND_MAX_SHIFT;
		// Deterministic setup to hash over entire row
		hft->Hft.TableControl->OportSelect.HashRand.Mask = (uint64_t)0x3f << hrShift;
		hft->Hft.TableControl->OportSelect.HashRand.Shift = hrShift;
		// Adaptive setup to take random entries in row
		hft->Hft.TableControl->OportSelectAdaptive.HashRand.Mask = (uint64_t)0x3f << hrShift;
		hft->Hft.TableControl->OportSelectAdaptive.HashRand.Shift = hrShift;

	} else {
		// An I/O switch requiring routing within partitions
		int numRows = getNumRowsMax(switchp->switchInfo.HierarchicalFDBCap/OPORTS_PER_FDB_ENTRY, sm_config.mfRouting.ioPartitions);
		Select32_t tsel1;

		hft->Hft.TableControl->FDBTop = numRows*sm_config.mfRouting.ioPartitions-1;
		hft->Hft.TableControl->FDBEntrySize = FDB_ENTRY_8;

		// Setup to select a row within the partition
		memset(&tsel1, 0, sizeof(tsel1));
		tsel1.Mask = mfTop->GroupPartitionMask;
		tsel1.Shift = mfTop->GroupPartitionShift - (getShift(numRows));

		// Setup to get to proper partition
		hft->Hft.TableControl->TableSelect.DSelect1 = tsel1;
		hft->Hft.TableControl->TableSelectAdaptive.DSelect1 = tsel1;
		// Setup to choose row within partition
		hft->Hft.TableControl->TableSelect.HashRand.Mask = numRows;
		hft->Hft.TableControl->TableSelectAdaptive.HashRand.Mask = numRows;

		// Switch this up so the same bits not used every switch
		int hrShift = mfSwp->GroupSwIdx % MF_HASHRAND_MAX_SHIFT;
		hft->Hft.TableControl->OportSelect.HashRand.Mask = (uint64_t)0x3f << hrShift;
		hft->Hft.TableControl->OportSelect.HashRand.Shift = hrShift;
		hft->Hft.TableControl->OportSelectAdaptive.HashRand.Mask = (uint64_t)0x3f << hrShift;
		hft->Hft.TableControl->OportSelectAdaptive.HashRand.Shift = hrShift;
	}

	return VSTATUS_OK;
}

static int
selectGlobalNmin(Topology_t * topop, Node_t *switchp, int *portGroup, int partition, int override, int dstGroup)
{
	MfTopology_t	*mfTop = (MfTopology_t *)topop->routingModule->data;
	MfNode_t		*mfSwp = (MfNode_t *)switchp->routingData;
	Node_t			*nextSwitchp;
	Port_t			*portp;
	int				p, rp;
	int				numPorts = 0;

	if (mfSwp->Tier == CORE_TIER) {
		bitset_t *uplinks = isIoSwitch(mfSwp) ?
								&mfSwp->PartitionLinks[partition] :
								&mfTop->GlobalLinks;

		for (p= bitset_find_first_one(uplinks); p>0;
			 p= bitset_find_next_one(uplinks, p+1)) {
			portp = sm_get_port(switchp, p);
			if (!sm_valid_port(portp) || portp->state <= IB_PORT_DOWN) continue;

			if (dstGroup >= 0) {
				nextSwitchp = sm_find_node(topop, portp->nodeno);
				if (!nextSwitchp || nextSwitchp->nodeInfo.NodeType != NI_TYPE_SWITCH)
					continue;

				// If no route from this intermediate group to the dst group, skip it
				if (!GroupClosureTest(((MfNode_t *)nextSwitchp->routingData)->Group, dstGroup))
					continue;
			}

			portGroup[numPorts] = p;
			numPorts++;
		}
		return numPorts;
	}

	// Global NMin at processor port of edge switch
	for (p= bitset_find_first_one(&mfSwp->PartitionLinks[partition]); p>0;
		 p= bitset_find_next_one(&mfSwp->PartitionLinks[partition], p+1)) {

		portp = sm_get_port(switchp, p);
		if (!sm_valid_port(portp) || portp->state <= IB_PORT_DOWN) continue;

		nextSwitchp = sm_find_node(topop, portp->nodeno);
		if (!nextSwitchp || nextSwitchp->nodeInfo.NodeType != NI_TYPE_SWITCH)
			continue;

		MfNode_t *mfNextSwp = (MfNode_t *)nextSwitchp->routingData;
		for (rp= bitset_find_first_one(&mfNextSwp->Groups); rp>=0;
			 rp= bitset_find_next_one(&mfNextSwp->Groups, rp+1)) {

			// If no route from this intermediate group to the dst group, skip it
			if (dstGroup >= 0 && !GroupClosureTest(rp, dstGroup)) continue;

			if (override) {
				// Fewer entries in table, don't add weighted entries
				portGroup[numPorts] = p;
				numPorts++;
				break;
			}

			//Only count routes to same partition
			if (!isIoSwitch(mfNextSwp) || (partition == getComputePartition(mfTop, rp))) {
				portGroup[numPorts] = p;
				numPorts++;
			}
		}
	}

	return numPorts;
}

static Status_t
addGlobalNminOverrideEntries(Topology_t * topop, Node_t* switchp, int port, int group, int portCount, int *portGroup)
{
	MfTopology_t	*mfTop = (MfTopology_t *)topop->routingModule->data;
	STL_HFT_DATA	*hftOverride;
	Status_t		s=VSTATUS_OK;
	STL_MATCH_DATA	mask;
	STL_MATCH_DATA	compare;

	if (!switchp->dirty.HftOverrides &&
		(s=init_override_hft(topop, switchp)) != VSTATUS_OK) {
		return s;
	}

	hftOverride = getDirtyOverrideTable(switchp, port);
	if (!hftOverride) {
		IB_LOG_INFINI_INFO_FMT(__func__,"Switch %s no override table", sm_nodeDescString(switchp));
		return VSTATUS_BAD;
	}

	memset(&mask, 0, sizeof(STL_MATCH_DATA));
	memset(&compare, 0, sizeof(STL_MATCH_DATA));
	mask.DLID = mfTop->GroupMask;

	compare.DLID = group << mfTop->GroupShift;

	int selection = (switchp->switchInfo.CapabilityMask.s.IsBcamOverrideSupported) ? STL_HFT_BCAM_OVERRIDE_DATA : STL_HFT_OVERRIDE_DATA;

	int overrideIndex = getOverrideEntryEnd(switchp, port, &mask, &compare, selection);

	if (overrideIndex < 0) {
		// in trouble
		IB_LOG_INFINI_INFO_FMT(__func__,"Switch %s override is full", sm_nodeDescString(switchp));
		return VSTATUS_BAD;
	}

	// Check current route data
	if (selection == STL_HFT_BCAM_OVERRIDE_DATA) {
		memset(&hftOverride->Hft.BcamOverrides[hftOverride->TableSize].RouteData, 0, sizeof(STL_HFT_BLK));

		int numRows = switchp->switchInfo.HierarchicalFDBCap/OPORTS_PER_FDB_ENTRY/switchp->switchInfo.HierarchicalOverrideCap;
		int nextPort = 0;
		int entry, address;

		for (address=0; address<numRows; address++) {
			for (entry=0; entry<OPORTS_PER_FDB_ENTRY; entry++) {
				if (nextPort == 0)
					shufflePorts(portGroup, portCount);

				hftOverride->Hft.BcamOverrides[hftOverride->TableSize].RouteData.Oports[(address*OPORTS_PER_FDB_ENTRY+entry)%64].s.PortNum =
					portGroup[nextPort];

				nextPort++;
				if (nextPort == portCount)
					nextPort = 0;
			}
		}

		STL_HFT_DATA* currentOverride = getHierTable(switchp, port, selection);
		if (!currentOverride) {
			IB_LOG_INFINI_INFO_FMT(__func__,"Switch %s BCAM override is bad", sm_nodeDescString(switchp));
			return VSTATUS_BAD;
		}

		if (!currentOverride->Hft.BcamOverrides[overrideIndex].s.Valid ||
			memcmp((void *)&currentOverride->Hft.BcamOverrides[overrideIndex].RouteData,
					(void *)&hftOverride->Hft.BcamOverrides[hftOverride->TableSize].RouteData,
					numRows*OPORTS_PER_FDB_ENTRY) != 0) {

			hftOverride->Hft.BcamOverrides[hftOverride->TableSize].Index = overrideIndex;
			hftOverride->Hft.BcamOverrides[hftOverride->TableSize].s.Valid = 1;
			hftOverride->Hft.BcamOverrides[hftOverride->TableSize].Mode = HFT_OVERRIDE_REPLACE_NMIN;
			hftOverride->BcamOverridesMask = mask;
			hftOverride->TableSize++;

			if (!currentOverride->Hft.BcamOverrides[overrideIndex].s.Valid) {
				// use mode to track which entries are dirty
				currentOverride->Hft.BcamOverrides[overrideIndex].Mode = HFT_OVERRIDE_REPLACE_NMIN;
			}
		}
	} else {
		memset(&hftOverride->Hft.Overrides[hftOverride->TableSize].RouteData, 0, sizeof(STL_HFT_BLK));

		int numRows = switchp->switchInfo.HierarchicalFDBCap/OPORTS_PER_FDB_ENTRY/switchp->switchInfo.HierarchicalOverrideCap;
		int nextPort = 0;
		int entry, address;

		for (address=0; address<numRows; address++) {
			for (entry=0; entry<OPORTS_PER_FDB_ENTRY; entry++) {
				if (nextPort == 0)
					shufflePorts(portGroup, portCount);

				hftOverride->Hft.Overrides[hftOverride->TableSize].RouteData.Oports[(address*OPORTS_PER_FDB_ENTRY+entry)%64].s.PortNum = portGroup[nextPort];

				nextPort++;
				if (nextPort == portCount)
					nextPort = 0;
			}
		}

		STL_HFT_DATA* currentOverride = getHierTable(switchp, port, selection);
		if (!currentOverride) {
			IB_LOG_INFINI_INFO_FMT(__func__,"Switch %s override is bad", sm_nodeDescString(switchp));
			return VSTATUS_BAD;
		}

		if (!currentOverride->Hft.Overrides[overrideIndex].s.Valid ||
			memcmp((void *)&currentOverride->Hft.Overrides[overrideIndex].RouteData,
					(void *)&hftOverride->Hft.Overrides[hftOverride->TableSize].RouteData,
					numRows*OPORTS_PER_FDB_ENTRY) != 0) {

			hftOverride->Hft.Overrides[hftOverride->TableSize].Index = overrideIndex;
			hftOverride->Hft.Overrides[hftOverride->TableSize].s.Valid = 1;
			hftOverride->Hft.Overrides[hftOverride->TableSize].Mode = HFT_OVERRIDE_REPLACE_NMIN;
			hftOverride->Hft.Overrides[hftOverride->TableSize].Mask = mask;
			hftOverride->Hft.Overrides[hftOverride->TableSize].Compare = compare;
			hftOverride->TableSize++;

			if (!currentOverride->Hft.Overrides[overrideIndex].s.Valid) {
				// use mode to track which entries are dirty
				currentOverride->Hft.Overrides[overrideIndex].Mode = HFT_OVERRIDE_REPLACE_NMIN;
			}
		}
	}

	if (sm_config.sm_debug_routing)
		IB_LOG_INFINI_INFO_FMT(__func__,"Switch %s global NMIN override to group %d entry %d",
				sm_nodeDescString(switchp), group, overrideIndex);

	return s;
}

static void
handleMissingGlobals(Topology_t * topop, Node_t *switchp, int partition)
{
	MfTopology_t	*mfTop = (MfTopology_t *)topop->routingModule->data;
	MfNode_t		*mfSwp = (MfNode_t *)switchp->routingData;

	if (!bitset_nset(&mfTop->GroupsMissingGlobal))
		return;

	if  (mfSwp->Tier == CORE_TIER) {
		int p;

		bitset_t		processedGroups;
		if (!bitset_init(&sm_pool, &processedGroups, mfTop->MaxGroupInUse+1))
			IB_FATAL_ERROR("handleMissingGlobals: No memory for MF setup, exiting.");

		bitset_t *uplinks = isIoSwitch(mfSwp) ?
				&mfSwp->PartitionLinks[partition] :
				&mfTop->GlobalLinks;

		for (p= bitset_find_first_one(uplinks); p>0;
			 p= bitset_find_next_one(uplinks, p+1)) {
			int group;
			Port_t *portp = sm_get_port(switchp, p);

			if (!sm_valid_port(portp) || portp->state <= IB_PORT_DOWN) continue;

			Node_t *neighborGroupSwp = sm_find_node(sm_topop, portp->nodeno);
			if (!neighborGroupSwp) continue;

			MfNode_t *mfNeighborSwp = (MfNode_t *)neighborGroupSwp->routingData;

			if (bitset_test(&mfTop->GroupsMissingGlobal, mfNeighborSwp->Group)) {
				if (bitset_test(&processedGroups, mfNeighborSwp->Group))
					continue;

				bitset_set(&processedGroups, mfNeighborSwp->Group);

				for (group = bitset_find_first_one(&mfTop->GroupsMissingGlobal); group >= 0;
					 group = bitset_find_next_one(&mfTop->GroupsMissingGlobal, group+1)) {

					if (mfNeighborSwp->Group == group) continue;

					if (!GroupClosureTest(mfNeighborSwp->Group, group)) {
						// setup override entry to dst group which skips bad intermediate groups
						int portGroup[256];
						int portCount = selectGlobalNmin(topop, switchp, portGroup, mfTop->IOPartition, 1, group);

						addGlobalNminOverrideEntries(topop, switchp, bitset_find_first_one(&mfTop->CoreLocalLinks),
													 group, portCount, portGroup);
					}
				}
			}
		}
		bitset_free(&processedGroups);
	}
}

// This is needed to allow non-minimal up routing when SRC_GRP!=DST_GRP
//
static Status_t
generateGlobalNonMin(Topology_t * topop, Node_t *switchp)
{
	MfTopology_t	*mfTop = (MfTopology_t *)topop->routingModule->data;
	MfNode_t		*mfSwp = (MfNode_t *)switchp->routingData;
	static int		printFirst = 1;
	Status_t		status = VSTATUS_OK;
	STL_HFT_DATA	*hft;
	int				block, nextPort, i, group;
	int				portGroup[switchesPerGroup(mfSwp)*bitset_nset(&mfTop->GlobalLinks)];
	int				portCount=0;
	int				numRows = 0;

	//
	// Setup control table
	//
	status = allocateGlobalNMinTableControl(mfTop, switchp);
	if (status != VSTATUS_OK)
		return status;

	//
	// Setup processor port route tables.
	//
	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *)&hft);
	if (status != VSTATUS_OK) return status;
	memset(hft, 0, sizeof(STL_HFT_DATA));

	hft->TableNum = globalNonMinTable;
	hft->TableType = STL_HFT_ROUTE_DATA;
	hft->TableSize = ((isComputeSwitch(mfSwp) || mfSwp->NumPartitions == 1) ) ?
						switchp->switchInfo.HierarchicalFDBCap/sm_config.mfRouting.routeTableFactor :
						switchp->switchInfo.HierarchicalFDBCap;

	hft->EntrySize = FDB_ENTRY_8;
	if (mfSwp->Tier == CORE_TIER)
		StlCombinePortMasks(hft->Ports, mfTop->CoreLocalPortmask);
	else
		StlCombinePortMasks(hft->Ports, mfTop->ProcessorPortmask);

	status = vs_pool_alloc(&sm_pool, hft->TableSize, &hft->Hft.HftPtr);
	if (status != VSTATUS_OK) {
		vs_pool_free(&sm_pool, (void *)hft);
		return status;
	}

	hft->next = switchp->hft[STL_HFT_ROUTE_DATA];
	switchp->hft[STL_HFT_ROUTE_DATA] = hft;

	memset(hft->Hft.HftPtr, 0x7f, hft->TableSize);

	if (isComputeSwitch(mfSwp) || mfSwp->NumPartitions == 1) {
		nextPort = 0;
		portCount = selectGlobalNmin(topop, switchp, portGroup, mfTop->ComputePartition, 0, -1);
		if (portCount) {
			for (block=0; block<STL_HFT_BLOCKS(hft->TableSize, OPORTS_PER_BLOCK); block++) {
				for (i=0; i<OPORTS_PER_BLOCK; i++) {
					if (nextPort == 0)
						shufflePorts(portGroup, portCount);

					hft->Hft.Routes[block].Oports[i].s.PortNum = portGroup[nextPort];
					hft->Hft.Routes[block].Oports[i].s.Xbit = 1;

					nextPort++;
					if (nextPort == portCount)
						nextPort = 0;
				}
			}
		}

	} else {
		int address, p;
		nextPort = 0;
		for (p=0; p<mfSwp->NumPartitions; p++) {
			portCount = selectGlobalNmin(topop, switchp, portGroup, p, 0, -1);

			nextPort = 0;
			for (address=p*numRows; address<p*numRows + numRows; address++) {
				for (i=0; i<OPORTS_PER_FDB_ENTRY; i++) {
					if (nextPort == 0)
						shufflePorts(portGroup, portCount);

					hft->Hft.Routes[address/OPORTS_PER_FDB_ENTRY].Oports[(address*OPORTS_PER_FDB_ENTRY+i)%64].s.PortNum = portGroup[nextPort];
					hft->Hft.Routes[address/OPORTS_PER_FDB_ENTRY].Oports[(address*OPORTS_PER_FDB_ENTRY+i)%64].s.Xbit = 1;

					nextPort++;
					if (nextPort == portCount)
						nextPort = 0;
				}
			}
		}
	}

	// Add GNON override for I/O groups from compute
	if (sm_config.mfRouting.ioGroups && isComputeSwitch(mfSwp) && mfSwp->Tier == EDGE_TIER) {
		for (group=0; group<sm_config.mfRouting.ioGroups; group++) {
			if (bitset_test(&mfTop->GroupsMissingGlobal, group)) continue;

			portCount = selectGlobalNmin(topop, switchp, portGroup, mfTop->IOPartition, 1, -1);
			addGlobalNminOverrideEntries(topop, switchp, bitset_find_first_one(&mfTop->ProcessorLinks),
										 group, portCount, portGroup);
		}
	}

	// Add GNON overrides for any groups missing global links
	if (bitset_nset(&mfTop->GroupsMissingGlobal) && mfSwp->Tier == CORE_TIER) {
		if (isComputeSwitch(mfSwp) || mfSwp->NumPartitions == 1) {
			handleMissingGlobals(topop, switchp, mfTop->ComputePartition);
		} else {
			int p;
			for (p=0; p<mfSwp->NumPartitions; p++) {
				handleMissingGlobals(topop, switchp, p);
			}
		}
	}

	if (sm_config.mfRouting.debug && printFirst) {
		char buf[256];
		FormatStlPortMask(buf, hft->Ports, switchp->nodeInfo.NumPorts+1, 256);
		FILE *global_non_min_file;
		if ((global_non_min_file = fopen("/var/log/global_non_min.txt","w"))) {
			fprintf(global_non_min_file, "%u,%u,%s: table %d", group, mfSwp->GroupSwIdx, buf, hft->TableNum);
			debug_print_hft(global_non_min_file, hft);
			fclose(global_non_min_file);
		}
		printFirst=0;
	}

	return VSTATUS_OK;
}

/////////////////////////////////////////////////////////////////////////////////////////////////////
//
//	Global Minimal Routing Methods
//
static Status_t
allocateGlobalMinTableControl(MfTopology_t * mfTop, Node_t *switchp, int tier, int numRowsPerEntry, int table)
{
	Status_t		status = VSTATUS_OK;
	MfNode_t		*mfSwp = (MfNode_t *)switchp->routingData;
	STL_HFT_DATA	*hft;

	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *)&hft);
	if (status != VSTATUS_OK) return status;
	memset(hft, 0, sizeof(STL_HFT_DATA));

	hft->TableNum = table;
	hft->TableType = STL_HFT_TABLE_CONTROL_DATA;

	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_TBL_CONTROL), &hft->Hft.HftPtr);
	if (status != VSTATUS_OK) {
		vs_pool_free(&sm_pool, (void *)hft);
		return status;
	}

	hft->next = switchp->hft[STL_HFT_TABLE_CONTROL_DATA];
	switchp->hft[STL_HFT_TABLE_CONTROL_DATA] = hft;

	memset(hft->Hft.HftPtr, 0, sizeof(STL_HFT_TBL_CONTROL));

	if (tier == EDGE_TIER) {
		if (table == globalMinTable) {
			StlAddPortToPortMask(hft->Ports, 0);
			StlCombinePortMasks(hft->Ports, mfTop->ProcessorPortmask);
			StlCombinePortMasks(hft->Ports, mfTop->EdgeLocalPortmask);
		} else {
			StlCombinePortMasks(hft->Ports, mfTop->ProcessorPortmask);
		}
	} else {
		if (table == globalMinTable) {
			StlAddPortToPortMask(hft->Ports, 0);
			StlCombinePortMasks(hft->Ports, mfTop->CoreLocalPortmask);
		} else {
			// global links use "all down"
			StlCombinePortMasks(hft->Ports, mfTop->CoreLocalPortmask);
		}
	}

	hft->Hft.TableControl->FDBTop = (mfTop->MaxGroupInUse+1)*numRowsPerEntry-1;
	hft->Hft.TableControl->FDBEntrySize = FDB_ENTRY_NONE;
	hft->Hft.TableControl->TableSelect.DSelect1.Mask = mfTop->GroupMask;
	hft->Hft.TableControl->TableSelect.DSelect1.Shift = mfTop->GroupShift - getShift(numRowsPerEntry);
	hft->Hft.TableControl->TableSelect.HashRand.Mask = numRowsPerEntry-1;
	hft->Hft.TableControl->TableSelectAdaptive = hft->Hft.TableControl->TableSelect;

	// Switch this up so the same bits not used every switch
	int hrShift = mfSwp->GroupSwIdx % MF_HASHRAND_MAX_SHIFT;
	hft->Hft.TableControl->OportSelect.HashRand.Mask = (uint64_t)0x3f << hrShift;
	hft->Hft.TableControl->OportSelect.HashRand.Shift = hrShift;
	hft->Hft.TableControl->OportSelectAdaptive.HashRand.Mask = (uint64_t)0x3f << hrShift;
	hft->Hft.TableControl->OportSelectAdaptive.HashRand.Shift = hrShift;

	return status;
}

static int
selectGlobalMin(Topology_t *topop, Node_t *switchp, Node_t *toSwitchp, uint16_t *curBestCost, int *oports)
{
	int				i, j, k, p, numPorts = 0;
	Node_t			*nextSwitchp;
	Port_t			*portp;
	uint16_t		bestCost = 0xffff;

	i = switchp->swIdx;
	j = toSwitchp->swIdx;
	if (i==j)
		return 0;

	bestCost = topop->cost[Index(i,j)];

	if (curBestCost && (*curBestCost < bestCost))
		return 0;

	for (p=1; p<=switchp->nodeInfo.NumPorts; p++) {
		portp = sm_get_port(switchp, p);

		if (!sm_valid_port(portp) || portp->state <= IB_PORT_DOWN)
			continue;

		nextSwitchp = sm_find_node(topop, portp->nodeno);
		if (nextSwitchp == NULL)
			continue;

		if (nextSwitchp->nodeInfo.NodeType != NI_TYPE_SWITCH)
			continue;

		k = nextSwitchp->swIdx;
		if (i == k) continue; // avoid loopback links

		if (topop->cost[Index(i, k)] + topop->cost[Index(k, j)] == bestCost) {
			oports[numPorts]= p;
			numPorts++;
		}
	}

	if (curBestCost)
		*curBestCost = bestCost;

	return numPorts;
}

static int
mergeRoutes(int portCount, int *portGroup, int newCount, int* newRoutes) {

	int newRoute, oldRoute, newPortCount = portCount;

	for (newRoute=0; newRoute<newCount; newRoute++) {
		for (oldRoute=0; oldRoute < portCount; oldRoute++) {

			if (portGroup[oldRoute] == newRoutes[newRoute])
				break;
		}
		if (oldRoute == portCount) {
			portGroup[newPortCount] = newRoutes[newRoute];
			newPortCount++;
		}
	}

	return newPortCount;
}

static int
selectGlobalMinToGroup(Topology_t *topop, Node_t *switchp, int toGroup, int *oports)
{
	MfTopology_t	*mfTop = (MfTopology_t *)topop->routingModule->data;
	Node_t 			*toGroupSwitchp = NULL;
	int				portCount = 0;
	uint16_t		bestCost = 0xffff;

	for_all_group_switches(mfTop, toGroupSwitchp, toGroup) {
		MfNode_t *mfToSwp = (MfNode_t *)toGroupSwitchp->routingData;
		if (mfToSwp->Tier != CORE_TIER) continue;
		int newRoutes[255];
		int pc = selectGlobalMin(topop, switchp, toGroupSwitchp, &bestCost, newRoutes);
		if (pc == 0) continue;

		portCount = mergeRoutes(portCount, oports, pc, newRoutes);
	}

	return portCount;
}

static int
selectGlobalMinDirect(Topology_t *topop, Node_t *switchp, int toGroup, int *portGroup, int *dirPortCount, int *dirPortGroup)
{
	MfTopology_t	*mfTop = (MfTopology_t *)topop->routingModule->data;
	MfNode_t		*mfSwp = (MfNode_t *)switchp->routingData;
	int				portCount = 0;
	int				dirCount = 0;
	Node_t			*viaSwitchp;
	int				direct;

	if (dirPortCount)
		*dirPortCount = 0;

	if (!GroupClosureTest(mfSwp->Group, toGroup)) {
		return selectGlobalMinToGroup(topop, switchp, toGroup, portGroup);
	}

	for_all_group_switches(mfTop, viaSwitchp, mfSwp->Group) {
		MfNode_t *mfViaSwp = (MfNode_t *)viaSwitchp->routingData;

		if (mfViaSwp->Tier != CORE_TIER) continue;
		if (!bitset_test(&mfViaSwp->Groups, toGroup)) continue;

		if (mfSwp->Tier == EDGE_TIER) {
			if (isComputeGroup(mfSwp->Group)) {
				// uplinks are partitioned
				if (sm_config.mfRouting.ioGroups) {
					if (isComputeGroup(toGroup)) {
						if (bitset_test(&mfViaSwp->Partitions, mfTop->IOPartition))
							continue;
					} else if (!bitset_test(&mfViaSwp->Partitions, mfTop->IOPartition))
						continue;
				}
			}

			// uplinks unique, add to end
			int pc = selectLocalMin(topop, switchp, viaSwitchp, &direct, &portGroup[portCount]);
			if (pc == 0) continue;

			if (dirPortGroup && direct) {
				memcpy(&dirPortGroup[dirCount], &portGroup[portCount], sizeof(int)*pc);
				dirCount += pc;
			}

			portCount += pc;

		} else {
			// merge routes with other downlinks
			int newRoutes[255];
			int pc = selectLocalMin(topop, switchp, viaSwitchp, &direct, newRoutes);

			if (pc == 0) continue;

			portCount = mergeRoutes(portCount, portGroup, pc, newRoutes);

			if (dirPortCount && direct) {
				dirCount = mergeRoutes(dirCount, dirPortGroup, pc, newRoutes);
			}
		}
	}

	if (dirPortCount)
		*dirPortCount = dirCount;

	return portCount;
}

static Status_t
allocateGlobalMinAllDownTableControl(MfTopology_t * mfTop, Node_t *switchp)
{
	Status_t		status = VSTATUS_OK;
	MfNode_t		*mfSwp = (MfNode_t *)switchp->routingData;
	STL_HFT_DATA	*hft;

	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *) &hft);
	if (status != VSTATUS_OK) return status;
	memset(hft, 0, sizeof(STL_HFT_DATA));

	StlCombinePortMasks(hft->Ports, mfTop->GlobalPortmask);

	hft->TableType = STL_HFT_TABLE_CONTROL_DATA;
	hft->TableNum = globalMinTable;

	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_TBL_CONTROL), &hft->Hft.HftPtr);
	if (status != VSTATUS_OK) {
		vs_pool_free(&sm_pool, (void *)hft);
		return status;
	}

	hft->next = switchp->hft[STL_HFT_TABLE_CONTROL_DATA];
	switchp->hft[STL_HFT_TABLE_CONTROL_DATA] = hft;

	memset(hft->Hft.HftPtr, 0, sizeof(STL_HFT_TBL_CONTROL));

	hft->Hft.TableControl->FDBTop = switchp->switchInfo.HierarchicalFDBCap/
					sm_config.mfRouting.routeTableFactor/OPORTS_PER_FDB_ENTRY-1;
	hft->Hft.TableControl->FDBEntrySize = FDB_ENTRY_8;
	hft->Hft.TableControl->TableSelect.HashRand.Mask = hft->Hft.TableControl->FDBTop;
	hft->Hft.TableControl->TableSelectAdaptive.HashRand.Mask = hft->Hft.TableControl->FDBTop;

	// Switch this up so the same bits not used every switch
	int hrShift = mfSwp->GroupSwIdx % MF_HASHRAND_MAX_SHIFT;
	hft->Hft.TableControl->OportSelect.HashRand.Mask = (uint64_t)0x3f << hrShift;
	hft->Hft.TableControl->OportSelect.HashRand.Shift = hrShift;
	hft->Hft.TableControl->OportSelectAdaptive.HashRand.Mask = (uint64_t)0x3f << hrShift;
	hft->Hft.TableControl->OportSelectAdaptive.HashRand.Shift = hrShift;

	return VSTATUS_OK;
}

static Status_t
addReflectiveOverrides(Topology_t * topop, Node_t* switchp, int portIndex)
{
	MfTopology_t	*mfTop = (MfTopology_t *)topop->routingModule->data;
	MfNode_t		*mfSwp = (MfNode_t *)switchp->routingData;
	STL_HFT_DATA	*hftOverride;
	Status_t		s=VSTATUS_OK;
	STL_MATCH_DATA	mask;
	STL_MATCH_DATA	compare;
	int				portGroup[256];
	int				g, p, portCount=0;

	if (!switchp->dirty.HftOverrides &&
		(s=init_override_hft(topop, switchp)) != VSTATUS_OK) {
		return s;
	}

	hftOverride = getDirtyOverrideTable(switchp, portIndex);
	if (!hftOverride) {
		IB_LOG_INFINI_INFO_FMT(__func__,"Switch %s no override table", sm_nodeDescString(switchp));
		return VSTATUS_BAD;
	}

	memset(&mask, 0, sizeof(STL_MATCH_DATA));
	for (g = bitset_find_first_one(&mfSwp->Groups); g>=0;
		 g = bitset_find_next_one(&mfSwp->Groups, g+1)) {

		memset(&mask, 0, sizeof(STL_MATCH_DATA));
		memset(&compare, 0, sizeof(STL_MATCH_DATA));

		mask.DLID = mfTop->GroupMask;
		compare.DLID = g << mfTop->GroupShift;
		
		int selection = (switchp->switchInfo.CapabilityMask.s.IsBcamOverrideSupported) ? STL_HFT_BCAM_OVERRIDE_DATA : STL_HFT_OVERRIDE_DATA;

		int overrideIndex = getOverrideEntryEnd(switchp, portIndex, &mask, &compare, selection);

		if (overrideIndex < 0) {
			// in trouble
			IB_LOG_INFINI_INFO_FMT(__func__,"Switch %s override is full", sm_nodeDescString(switchp));
			return VSTATUS_BAD;
		}

		portCount=0;
		for (p= bitset_find_first_one(&mfTop->GlobalLinks); p>0;
			 p= bitset_find_next_one(&mfTop->GlobalLinks, p+1)) {
			Port_t *portp = sm_get_port(switchp, p);

			if (!sm_valid_port(portp) || portp->state <= IB_PORT_DOWN) continue;

			Node_t *swp = sm_find_node(sm_topop, portp->nodeno);
			if (!swp) continue;

			if (((MfNode_t *)swp->routingData)->Group == g) {
				portGroup[portCount]= p;
				portCount++;
				if (portCount >= sm_config.mfRouting.linkAggregation)
					break;
			}
		}

		// Check current route data
		if (selection == STL_HFT_BCAM_OVERRIDE_DATA) {
			memset(&hftOverride->Hft.BcamOverrides[hftOverride->TableSize].RouteData, 0, sizeof(STL_HFT_BLK));

			int numRows = switchp->switchInfo.HierarchicalFDBCap/OPORTS_PER_FDB_ENTRY/switchp->switchInfo.HierarchicalOverrideCap;
			int nextPort = 0;
			int entry, address;
		
			for (address=0; address<numRows; address++) {
				for (entry=0; entry<OPORTS_PER_FDB_ENTRY; entry++) {
					if (nextPort == 0)
						shufflePorts(portGroup, portCount);
		
					hftOverride->Hft.BcamOverrides[hftOverride->TableSize].RouteData.Oports[(address*OPORTS_PER_FDB_ENTRY+entry)%64].s.PortNum =
						portGroup[nextPort];
		
					nextPort++;
					if (nextPort == portCount)
						nextPort = 0;
				}
			}

			STL_HFT_DATA* currentOverride = getHierTable(switchp, portIndex, selection);
			if (!currentOverride) {
				IB_LOG_INFINI_INFO_FMT(__func__,"Switch %s BCAM override is bad", sm_nodeDescString(switchp));
				return VSTATUS_BAD;
			}

			if (!currentOverride->Hft.BcamOverrides[overrideIndex].s.Valid ||
				memcmp((void *)&currentOverride->Hft.BcamOverrides[overrideIndex].RouteData,
					(void *)&hftOverride->Hft.BcamOverrides[hftOverride->TableSize].RouteData,
					numRows*OPORTS_PER_FDB_ENTRY) != 0) {

				hftOverride->Hft.BcamOverrides[hftOverride->TableSize].Index = overrideIndex;
				hftOverride->Hft.BcamOverrides[hftOverride->TableSize].s.Valid = 1;
				hftOverride->Hft.BcamOverrides[hftOverride->TableSize].Mode = HFT_OVERRIDE_REPLACE_MIN;
				hftOverride->BcamOverridesMask = mask;
				hftOverride->TableSize++;

				if (!currentOverride->Hft.BcamOverrides[overrideIndex].s.Valid) {
					// use mode to track which entries are dirty
					currentOverride->Hft.BcamOverrides[overrideIndex].Mode = HFT_OVERRIDE_REPLACE_MIN;
				}
			}
		} else {
			memset(&hftOverride->Hft.Overrides[hftOverride->TableSize].RouteData, 0, sizeof(STL_HFT_BLK));

			int numRows = switchp->switchInfo.HierarchicalFDBCap/OPORTS_PER_FDB_ENTRY/switchp->switchInfo.HierarchicalOverrideCap;
			int nextPort = 0;
			int entry, address;
		
			for (address=0; address<numRows; address++) {
				for (entry=0; entry<OPORTS_PER_FDB_ENTRY; entry++) {
					if (nextPort == 0)
						shufflePorts(portGroup, portCount);
		
					hftOverride->Hft.Overrides[hftOverride->TableSize].RouteData.Oports[(address*OPORTS_PER_FDB_ENTRY+entry)%64].s.PortNum =
						portGroup[nextPort];
		
					nextPort++;
					if (nextPort == portCount)
						nextPort = 0;
				}
			}

			STL_HFT_DATA* currentOverride = getHierTable(switchp, portIndex, selection);
			if (!currentOverride) {
				IB_LOG_INFINI_INFO_FMT(__func__,"Switch %s override is bad", sm_nodeDescString(switchp));
				return VSTATUS_BAD;
			}

			if (!currentOverride->Hft.Overrides[overrideIndex].s.Valid ||
				memcmp((void *)&currentOverride->Hft.Overrides[overrideIndex].RouteData,
					(void *)&hftOverride->Hft.Overrides[hftOverride->TableSize].RouteData,
					numRows*OPORTS_PER_FDB_ENTRY) != 0) {

				hftOverride->Hft.Overrides[hftOverride->TableSize].Index = overrideIndex;
				hftOverride->Hft.Overrides[hftOverride->TableSize].s.Valid = 1;
				hftOverride->Hft.Overrides[hftOverride->TableSize].Mode = HFT_OVERRIDE_REPLACE_MIN;
				hftOverride->Hft.Overrides[hftOverride->TableSize].Mask = mask;
				hftOverride->Hft.Overrides[hftOverride->TableSize].Compare = compare;
				hftOverride->TableSize++;

				if (!currentOverride->Hft.Overrides[overrideIndex].s.Valid) {
					// use mode to track which entries are dirty
					currentOverride->Hft.Overrides[overrideIndex].Mode = HFT_OVERRIDE_REPLACE_MIN;
				}
			}
		}
	}

	return s;
}

//
//  Global Minimal all downlinks at core tier.
//
static Status_t
generateGlobalMinAllDownlinks(Topology_t * topop, Node_t *switchp)
{
	MfTopology_t	*mfTop = (MfTopology_t *)topop->routingModule->data;
	MfNode_t		*mfSwp = (MfNode_t *)switchp->routingData;
	Status_t		status = VSTATUS_OK;
	Port_t			*portp;
	int				address, nextPort, p, i;
	int				portGroup[256];
	int				portCount=0;
	static int		printFirst = 1;
	STL_HFT_DATA	*hft;

	if (mfSwp->Tier != CORE_TIER) {
		return status;
	}

	//
	// Setup control table
	//
	status = allocateGlobalMinAllDownTableControl(mfTop, switchp);
	if (status != VSTATUS_OK) {
		return status;
	}

	//
	// Setup route table
	//
	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *) &hft);
	if (status != VSTATUS_OK) return status;
	memset(hft, 0, sizeof(STL_HFT_DATA));

	StlCombinePortMasks(hft->Ports, mfTop->GlobalPortmask);
	hft->TableType = STL_HFT_ROUTE_DATA;
	hft->TableNum = globalMinTable;
	hft->TableSize = switchp->switchInfo.HierarchicalFDBCap/sm_config.mfRouting.routeTableFactor;
	hft->EntrySize = FDB_ENTRY_8;

	status = vs_pool_alloc(&sm_pool, hft->TableSize, &hft->Hft.HftPtr);
	if (status != VSTATUS_OK) {
		vs_pool_free(&sm_pool, (void *)hft);
		return status;
	}
	hft->next = switchp->hft[STL_HFT_ROUTE_DATA];
	switchp->hft[STL_HFT_ROUTE_DATA] = hft;

	memset(hft->Hft.HftPtr, 0x7f, hft->TableSize);

	portCount = 0;
	for (p= bitset_find_first_one(&mfTop->CoreLocalLinks); p>0;
		 p= bitset_find_next_one(&mfTop->CoreLocalLinks, p+1)) {
		portp = sm_get_port(switchp, p);
		if (!sm_valid_port(portp) || portp->state <= IB_PORT_DOWN) continue;
		portGroup[portCount] = p;
		portCount++;
	}

	if (!portCount)
		return status;

	nextPort = 0;
	for (address=0; address<(hft->TableSize/OPORTS_PER_FDB_ENTRY); address++) {
		for (i=0; i<OPORTS_PER_FDB_ENTRY; i++) {
			if (nextPort == 0)
				shufflePorts(portGroup, portCount);

			hft->Hft.Routes[address/OPORTS_PER_FDB_ENTRY].Oports[(address*OPORTS_PER_FDB_ENTRY+i)%64].s.PortNum = portGroup[nextPort];
			hft->Hft.Routes[address/OPORTS_PER_FDB_ENTRY].Oports[(address*OPORTS_PER_FDB_ENTRY+i)%64].s.Xbit = 1;

			nextPort++;
			if (nextPort == portCount)
				nextPort = 0;
		}
	}

	if (sm_config.mfRouting.debug && printFirst) {
		char buf[256];
		FormatStlPortMask(buf, hft->Ports, switchp->nodeInfo.NumPorts+1, 256);
		FILE *global_all_file;
		if ((global_all_file = fopen("/var/log/global_all.txt","w"))) {
			fprintf(global_all_file, "%u,%u,%s: table %d", mfSwp->Group, mfSwp->GroupSwIdx, buf, hft->TableNum);
			debug_print_hft(global_all_file, hft);
			fclose(global_all_file);
			printFirst = 0;
		}
	}

	return status;
}

static Status_t
addAllDownOverrides(Topology_t * topop, Node_t* switchp, int group, int port, int portCount, int* portGroup)
{
	MfTopology_t	*mfTop = (MfTopology_t *)topop->routingModule->data;
	STL_HFT_DATA	*hftOverride;
	Status_t		s=VSTATUS_OK;
	STL_MATCH_DATA	mask;
	STL_MATCH_DATA	compare;

	if (!switchp->dirty.HftOverrides &&
		(s=init_override_hft(topop, switchp)) != VSTATUS_OK) {
		return s;
	}

	hftOverride = getDirtyOverrideTable(switchp, port);
	if (!hftOverride) {
		IB_LOG_INFINI_INFO_FMT(__func__,"Switch %s no override table", sm_nodeDescString(switchp));
		return VSTATUS_BAD;
	}

	memset(&mask, 0, sizeof(STL_MATCH_DATA));
	memset(&compare, 0, sizeof(STL_MATCH_DATA));
	mask.DLID = mfTop->GroupMask;
	compare.DLID = (group << mfTop->GroupShift);
	int selection = (switchp->switchInfo.CapabilityMask.s.IsBcamOverrideSupported) ? STL_HFT_BCAM_OVERRIDE_DATA : STL_HFT_OVERRIDE_DATA;

	int overrideIndex = getOverrideEntry(switchp, port, &mask, &compare, selection);
	if (overrideIndex < 0) {
		// in trouble
		IB_LOG_INFINI_INFO_FMT(__func__, "Switch %s override is full", sm_nodeDescString(switchp));
		return VSTATUS_BAD;
	}

	if (selection == STL_HFT_BCAM_OVERRIDE_DATA) {
		// Check current route data
		memset(&hftOverride->Hft.BcamOverrides[hftOverride->TableSize].RouteData, 0, sizeof(STL_HFT_BLK));
		int numRows = switchp->switchInfo.HierarchicalFDBCap/OPORTS_PER_FDB_ENTRY/switchp->switchInfo.HierarchicalOverrideCap;
		int nextPort = 0;
		int entry, address;

		for (address=0; address<numRows; address++) {
			for (entry=0; entry < OPORTS_PER_FDB_ENTRY; entry++) {
				if (nextPort == 0)
					shufflePorts(portGroup, portCount);

				hftOverride->Hft.BcamOverrides[hftOverride->TableSize].RouteData.Oports[(address*OPORTS_PER_FDB_ENTRY+entry)%64].s.PortNum =
					portGroup[nextPort];

				nextPort++;
				if (nextPort == portCount)
					nextPort = 0;
			}
		}

		STL_HFT_DATA* currentOverride = getHierTable(switchp, port, selection);
		if (!currentOverride) {
			IB_LOG_INFINI_INFO_FMT(__func__,"Switch %s BCAM override is bad", sm_nodeDescString(switchp));
			return VSTATUS_BAD;
		}

		if (!currentOverride->Hft.BcamOverrides[overrideIndex].s.Valid ||
				memcmp((void *)&currentOverride->Hft.BcamOverrides[overrideIndex].RouteData,
				(void *)&hftOverride->Hft.BcamOverrides[hftOverride->TableSize].RouteData,
				numRows*OPORTS_PER_FDB_ENTRY) != 0) {

			hftOverride->Hft.BcamOverrides[hftOverride->TableSize].Index = overrideIndex;
			hftOverride->Hft.BcamOverrides[hftOverride->TableSize].s.Valid = 1;
			hftOverride->Hft.BcamOverrides[hftOverride->TableSize].Mode = HFT_OVERRIDE_REPLACE_MIN;
			hftOverride->BcamOverridesMask = mask;
			hftOverride->TableSize++;

			if (!currentOverride->Hft.BcamOverrides[overrideIndex].s.Valid) {
				// use mode to track which entries are dirty
				currentOverride->Hft.BcamOverrides[overrideIndex].Mode = HFT_OVERRIDE_REPLACE_MIN;
			}
		}
	} else {
		// Check current route data
		memset(&hftOverride->Hft.Overrides[hftOverride->TableSize].RouteData, 0, sizeof(STL_HFT_BLK));
		int numRows = switchp->switchInfo.HierarchicalFDBCap/OPORTS_PER_FDB_ENTRY/switchp->switchInfo.HierarchicalOverrideCap;
		int nextPort = 0;
		int entry, address;

		for (address=0; address<numRows; address++) {
			for (entry=0; entry < OPORTS_PER_FDB_ENTRY; entry++) {
				if (nextPort == 0)
					shufflePorts(portGroup, portCount);

				hftOverride->Hft.Overrides[hftOverride->TableSize].RouteData.Oports[(address*OPORTS_PER_FDB_ENTRY+entry)%64].s.PortNum =
					portGroup[nextPort];

				nextPort++;
				if (nextPort == portCount)
					nextPort = 0;
			}
		}

		STL_HFT_DATA* currentOverride = getHierTable(switchp, port, STL_HFT_OVERRIDE_DATA);
		if (!currentOverride) {
			IB_LOG_INFINI_INFO_FMT(__func__,"Switch %s override is bad", sm_nodeDescString(switchp));
			return VSTATUS_BAD;
		}

		if (!currentOverride->Hft.Overrides[overrideIndex].s.Valid ||
				memcmp((void *)&currentOverride->Hft.Overrides[overrideIndex].RouteData,
				(void *)&hftOverride->Hft.Overrides[hftOverride->TableSize].RouteData,
				numRows*OPORTS_PER_FDB_ENTRY) != 0) {

			hftOverride->Hft.Overrides[hftOverride->TableSize].Index = overrideIndex;
			hftOverride->Hft.Overrides[hftOverride->TableSize].s.Valid = 1;
			hftOverride->Hft.Overrides[hftOverride->TableSize].Mode = HFT_OVERRIDE_REPLACE_MIN;
			hftOverride->Hft.Overrides[hftOverride->TableSize].Mask = mask;
			hftOverride->Hft.Overrides[hftOverride->TableSize].Compare = compare;
			hftOverride->TableSize++;

			if (!currentOverride->Hft.Overrides[overrideIndex].s.Valid) {
				// use mode to track which entries are dirty
				currentOverride->Hft.Overrides[overrideIndex].Mode = HFT_OVERRIDE_REPLACE_MIN;
			}
		}
	}

	if (sm_config.sm_debug_routing)
		IB_LOG_INFINI_INFO_FMT(__func__,"Switch %s all down override to group %d DLID 0x%x entry %d",
				sm_nodeDescString(switchp), group, compare.DLID, overrideIndex);

	return s;
}

static boolean
_fill_stl_switch_telemetry_exchange(Topology_t *topop, Node_t *nodep, uint8_t portIndex, STL_SWITCH_TELEM_EXG_CONFIG *tec, STL_SWITCH_TELEM_EXG_TX_PORT_BLK *teb, STL_PORTMASK *portmask, boolean *allPorts,
	STL_PORT_INFO_EXTENSION *pie)
{
	return sm_routing_func_fill_stl_switch_telemetry_exchange(topop, nodep, portIndex, tec, teb, portmask, allPorts, pie);
}

static Status_t
handleMissingLocals(Topology_t * topop, Node_t *switchp)
{
	MfTopology_t	*mfTop = (MfTopology_t *)topop->routingModule->data;
	MfNode_t		*mfSwp = (MfNode_t *)switchp->routingData;
	Node_t			*toSwitchp;
	Port_t			*portp;
	Status_t		s, status = VSTATUS_OK;
	bitset_t		connectedSwIndices;
	int				p, group;
	int				portCount = 0;
	int				portGroup[MAX_STL_PORTS+1];

	if (!bitset_test(&mfTop->GroupsLocalDisruption, mfSwp->Group))
		return VSTATUS_OK;

	if (!bitset_init(&sm_pool, &connectedSwIndices, switchesPerGroup(mfSwp)+1)) {
		IB_FATAL_ERROR("handleMissingLocals: No memory for MF setup, exiting.");
	}

	for (group = 0; group <= mfTop->MaxGroup; group++) {
		if (!bitset_test(&mfTop->GroupsInUse, group)) continue;
		if (group == mfSwp->Group) continue;

		int overrideNeeded = 0;
		bitset_clear_all(&connectedSwIndices);

		for_all_group_switches(mfTop, toSwitchp, mfSwp->Group) {
			if (switchp == toSwitchp) continue;
			MfNode_t *mfToSwp = (MfNode_t *)toSwitchp->routingData;

			if (mfToSwp->Tier != EDGE_TIER) continue;

			if (!mfToSwp->NotConnAllNextTier) {
				// This edge switch connects to all uplinks, so it connects to all groups.
				bitset_set(&connectedSwIndices, mfToSwp->GroupSwIdx);
				continue;
			}

			// Determine if this edge switch connects to a core switch for this group
			int connectsToGroup = 0;
			for (p=bitset_find_first_one(&mfTop->EdgeLocalLinks); p>0;
					p=bitset_find_next_one(&mfTop->EdgeLocalLinks, p+1)) {

				portp = sm_get_port(toSwitchp, p);
				if (!sm_valid_port(portp) || portp->state <= IB_PORT_DOWN)
					continue;

				Node_t *viaSwitchp = sm_find_node(topop, portp->nodeno);
				if (!viaSwitchp || viaSwitchp->nodeInfo.NodeType != NI_TYPE_SWITCH)
					continue;

				MfNode_t *mfViaSwp = (MfNode_t *)viaSwitchp->routingData;
				if (bitset_test(&mfViaSwp->Groups, group)) {
					// This edge switch connects to a core switch that can route to this dest group
					connectsToGroup = 1;
					break;
				}
			}

			if (connectsToGroup) {
				bitset_set(&connectedSwIndices, mfToSwp->GroupSwIdx);
			} else {
				// This destination group has an edge switch that cannot reach it.
				overrideNeeded = 1;
			}
		}

		if (!overrideNeeded)
			continue; // All edge switches can reach this group

		// Add override entry for all ports that connect to a valid switch for this group
		portCount = 0;
		for (p=bitset_find_first_one(&mfTop->CoreLocalLinks); p>0;
				p=bitset_find_next_one(&mfTop->CoreLocalLinks, p+1)) {

			portp = sm_get_port(switchp, p);
			if (!sm_valid_port(portp) || portp->state <= IB_PORT_DOWN) continue;

			toSwitchp = sm_find_node(sm_topop, portp->nodeno);
			if (!toSwitchp) continue;

			MfNode_t *mfToSwp = (MfNode_t *)toSwitchp->routingData;
			if (bitset_test(&connectedSwIndices, mfToSwp->GroupSwIdx)) {
				portGroup[portCount] = p;
				portCount++;
			}
		}

		s = addAllDownOverrides(topop, switchp, group, bitset_find_first_one(&mfTop->GlobalLinks), portCount, portGroup);
		if (s != VSTATUS_OK)
			status = s;
	}

	bitset_free(&connectedSwIndices);
	return status;
}

//
//  Generate Global Minimal tables.
//
static Status_t
generateGlobalMin(Topology_t * topop, Node_t *switchp)
{
	MfTopology_t	*mfTop = (MfTopology_t *)topop->routingModule->data;
	MfNode_t		*mfSwp = (MfNode_t *)switchp->routingData;
	static int		printFirst = 1;
	Status_t		status = VSTATUS_OK;
	STL_HFT_DATA	*hft, *hftRestricted=NULL;
	int				portGroup[256];
	int				dirPortGroup[256];
	int				destGroup;

	int tableRows = switchp->switchInfo.HierarchicalFDBCap/OPORTS_PER_FDB_ENTRY;
	int numRows = MIN(getNumRowsMax(tableRows, mfTop->MaxGroup),
					  getNumRowsMin(tableRows, bitset_nset(&mfTop->EdgeLocalLinks)));

	if (mfSwp->Tier == CORE_TIER) {
		generateGlobalMinAllDownlinks(topop, switchp);
		addReflectiveOverrides(topop, switchp, bitset_find_first_one(&mfTop->GlobalLinks));
		handleMissingLocals(topop, switchp);
	}

	//
	// Setup control table
	//
	if ((status = allocateGlobalMinTableControl(mfTop, switchp, mfSwp->Tier, numRows, globalMinTable)) != VSTATUS_OK ||
		(status = allocateGlobalMinTableControl(mfTop, switchp, mfSwp->Tier, numRows, globalMinRestrictedTable)) != VSTATUS_OK) {
		return status;
	}

	// Allocate global min table
	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *)&hft);
	if (status != VSTATUS_OK) return status;
	memset(hft, 0, sizeof(STL_HFT_DATA));

	hft->TableNum = globalMinTable;
	hft->TableType = STL_HFT_ROUTE_DATA;
	hft->TableSize = STL_HFT_BLOCKS(mfTop->MaxGroup*numRows*OPORTS_PER_FDB_ENTRY, OPORTS_PER_BLOCK) * OPORTS_PER_BLOCK;
	hft->EntrySize = FDB_ENTRY_NONE;

	if (mfSwp->Tier == EDGE_TIER) {
		StlAddPortToPortMask(hft->Ports, 0);
		StlCombinePortMasks(hft->Ports, mfTop->ProcessorPortmask);
		StlCombinePortMasks(hft->Ports, mfTop->EdgeLocalPortmask);
	} else {
		StlAddPortToPortMask(hft->Ports, 0);
		StlCombinePortMasks(hft->Ports, mfTop->CoreLocalPortmask);
	}

	status = vs_pool_alloc(&sm_pool, hft->TableSize, &hft->Hft.HftPtr);
	if (status != VSTATUS_OK) {
		vs_pool_free(&sm_pool, (void *)hft);
		return status;
	}

	hft->next = switchp->hft[STL_HFT_ROUTE_DATA];
	switchp->hft[STL_HFT_ROUTE_DATA] = hft;
	memset(hft->Hft.HftPtr, 0x7f, hft->TableSize);

	// Allocate global min restricted table
	if (mfSwp->Tier == EDGE_TIER || bitset_nset(&mfSwp->Groups)) {
		status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *)&hftRestricted);
		if (status != VSTATUS_OK) return status;
		memset(hftRestricted, 0, sizeof(STL_HFT_DATA));

		hftRestricted->TableNum = globalMinRestrictedTable;
		hftRestricted->TableType = STL_HFT_ROUTE_DATA;
		hftRestricted->TableSize = STL_HFT_BLOCKS(mfTop->MaxGroup*numRows*OPORTS_PER_FDB_ENTRY, OPORTS_PER_BLOCK) * OPORTS_PER_BLOCK;
		hftRestricted->EntrySize = FDB_ENTRY_NONE;

		if (mfSwp->Tier == EDGE_TIER) {
			StlCombinePortMasks(hftRestricted->Ports, mfTop->ProcessorPortmask);
		} else {
			StlCombinePortMasks(hftRestricted->Ports, mfTop->CoreLocalPortmask);
		}

		status = vs_pool_alloc(&sm_pool, hftRestricted->TableSize, &hftRestricted->Hft.HftPtr);
		if (status != VSTATUS_OK) {
			vs_pool_free(&sm_pool, (void *)hftRestricted);
			return status;
		}

		hftRestricted->next = switchp->hft[STL_HFT_ROUTE_DATA];
		switchp->hft[STL_HFT_ROUTE_DATA] = hftRestricted;
		memset(hftRestricted->Hft.HftPtr, 0x7f, hftRestricted->TableSize);
	}

	if (sm_config.mfRouting.debug && mfSwp->Tier == CORE_TIER) {
		IB_LOG_INFINI_INFO_FMT(__func__,"Switch %s", sm_nodeDescString(switchp));
		bitset_info_log(&mfSwp->Groups, "connected to groups");
	}

	for (destGroup=bitset_find_first_one(&mfTop->GroupsInUse); destGroup>=0;
		 destGroup=bitset_find_next_one(&mfTop->GroupsInUse, destGroup+1)) {

		if (mfSwp->Group == destGroup) continue;

		int p, portCount = 0, dirPortCount = 0;

		if (bitset_test(&mfSwp->Groups, destGroup)) {
			// This switch is directly connected to dest group, add local globals.
			for (p= bitset_find_first_one(&mfTop->GlobalLinks); p>0;
				 p= bitset_find_next_one(&mfTop->GlobalLinks, p+1)) {
				Port_t *portp = sm_get_port(switchp, p);

				if (!sm_valid_port(portp) || portp->state <= IB_PORT_DOWN) continue;

				Node_t *swp = sm_find_node(sm_topop, portp->nodeno);
				if (!swp) continue;

				if (((MfNode_t *)swp->routingData)->Group == destGroup) {
					portGroup[portCount]= p;
					portCount++;
				}
			}

			if (hftRestricted) {
				memcpy(dirPortGroup, portGroup, sizeof(int)*portCount);
				dirPortCount = portCount;
			}

		} else if (mfSwp->Tier == EDGE_TIER) {
			portCount = selectGlobalMinDirect(topop, switchp, destGroup, portGroup, &dirPortCount, dirPortGroup);
		} else {
			portCount = selectGlobalMinDirect(topop, switchp, destGroup, portGroup, NULL, NULL);
		}

		if (portCount == 0) continue;

		int startAddress = numRows*destGroup;
		int entriesPerRow = getEntriesPerRow(portCount, numRows);
		int address, entry, nextPort = 0;

		for (address=startAddress; address<startAddress+numRows; address++) {
			for (entry=0; entry<(entriesPerRow ? entriesPerRow : OPORTS_PER_FDB_ENTRY); entry++) {
				if (!entriesPerRow && nextPort == 0)
					shufflePorts(portGroup, portCount);

				hft->Hft.Routes[address/OPORTS_PER_FDB_ENTRY].Oports[(address*OPORTS_PER_FDB_ENTRY+entry)%OPORTS_PER_BLOCK].s.PortNum = portGroup[nextPort];

				nextPort++;
				if (nextPort == portCount)
					nextPort = 0;
			}
		}

		if (dirPortCount == 0) continue;

		entriesPerRow = getEntriesPerRow(dirPortCount, numRows);
		nextPort = 0;

		for (address=startAddress; address<startAddress+numRows; address++) {
			for (entry=0; entry<(entriesPerRow ? entriesPerRow : OPORTS_PER_FDB_ENTRY); entry++) {
				if (!entriesPerRow && nextPort == 0)
					shufflePorts(dirPortGroup, dirPortCount);

				hftRestricted->Hft.Routes[address/OPORTS_PER_FDB_ENTRY].Oports[(address*OPORTS_PER_FDB_ENTRY+entry)%OPORTS_PER_BLOCK].s.PortNum = dirPortGroup[nextPort];

				nextPort++;
				if (nextPort == dirPortCount)
					nextPort = 0;
			}
		}
	}

	if (sm_config.mfRouting.debug && printFirst) {
		char buf[256];
		FormatStlPortMask(buf, hft->Ports, switchp->nodeInfo.NumPorts+1, 256);
		FILE *global_min_file;
		if ((global_min_file = fopen("/var/log/global_min.txt","w"))) {
			fprintf(global_min_file, "%u,%u,%s: table %d", mfSwp->Group, mfSwp->GroupSwIdx, buf, hft->TableNum);
			debug_print_hft(global_min_file, hft);
			fclose(global_min_file);
		}
		printFirst = 0;
	}

	return VSTATUS_OK;
}

/////////////////////////////////////////////////////////////////////////////////////////////////////
//
//	Setup megafly routing on fabric change
//
static Status_t
_init_switch_hfts(Topology_t * topop, int * routingNeeded, int * rebalance)
{
	MfTopology_t	*mfTop = (MfTopology_t *)topop->routingModule->data;
	Status_t		status = VSTATUS_OK;
	Node_t*			switchp;
	int				group;
	uint64_t		sTime, eTime;

	if (!(topology_cost_path_changes || *rebalance)) {
		return VSTATUS_OK;
	}

	if (topop != sm_topop)
		return VSTATUS_BAD;

	if (smDebugPerf) {
		vs_time_get(&sTime);
		IB_LOG_INFINI_INFO0("entry");
	}

	for (group = 0; group < mfTop->MaxGroup; group++) {
		for_all_group_switches(mfTop, switchp, group) {
			//
			// Generate general control tables if not already setup
			//
			if (!topology_passcount || !bitset_test(&old_switchesInUse, switchp->swIdx)) {
				init_control_hft(topop, switchp);
				init_hft_selects(topop, switchp);
 			}

			init_override_hft(topop, switchp);

			//
			// Generate routing tables
			//
			if ((status = generateLocal(topop, switchp)) != VSTATUS_OK) {
				return status;
			}

			if ((status = generateLocalMin(topop, switchp)) != VSTATUS_OK) {
				return status;
			}

			if ((status = generateGlobalMin(topop, switchp)) != VSTATUS_OK) {
				return status;
			}

			if ((status = generateGlobalNonMin(topop, switchp)) != VSTATUS_OK) {
				return status;
			}
		}
	}

	*rebalance = 1;
	routing_recalculated = 1;

	if (smDebugPerf) {
		vs_time_get(&eTime);
		IB_LOG_INFINI_INFO("END MF routing setup; elapsed time(usecs)=", (int)(eTime-sTime));
	}

	return status;
}


/////////////////////////////////////////////////////////////////////////////////////////////////////
//
//	Discovery methods
//
static Status_t
_discover_node_port(Topology_t *topop, Node_t *nodep, Port_t *portp, void *context)
{
	Node_t			*neighbor;
	MfTopology_t	*mfTop = (MfTopology_t *)topop->routingModule->data;

	if (nodep->nodeInfo.NodeType != NI_TYPE_SWITCH)
		return VSTATUS_OK;

	// If this is the first time the RM has seen this switch, setup the routing data
	// and queue it.  If LID assignment strategy is hierarchical, the RM has already
	// processed this switch during LID assignment.
	if (!nodep->routingData &&
		queueSwitch(topop, nodep) != VSTATUS_OK) {
		return VSTATUS_BAD;
	}

	MfNode_t* mfSwp = (MfNode_t*)nodep->routingData;
	neighbor = sm_find_node(topop, portp->nodeno);
	if (neighbor) {
		if (neighbor->nodeInfo.NodeType != NI_TYPE_SWITCH) {
			bitset_set(&mfTop->ProcessorLinks, portp->index);
			mfSwp->Tier = EDGE_TIER;

		} else {
			if (!neighbor->routingData && queueSwitch(topop, neighbor) != VSTATUS_OK)
				return VSTATUS_BAD;

			MfNode_t* mfNeighborSwp = (MfNode_t*)neighbor->routingData;
			if (mfSwp->Group != mfNeighborSwp->Group) {
				GroupClosureSet(mfSwp->Group, mfNeighborSwp->Group);
				bitset_set(&mfTop->GlobalLinks, portp->index);
				bitset_set(&mfSwp->Groups, mfNeighborSwp->Group);
				bitset_set(&mfNeighborSwp->Groups, mfSwp->Group);
				mfSwp->Tier = mfNeighborSwp->Tier = CORE_TIER;

				if (!isIoSwitch(mfSwp) || !isIoSwitch(mfNeighborSwp)) {
					// from io group, only looking at compute partitions
					bitset_set(&mfSwp->Partitions, getDstPartition(mfTop, mfSwp, mfNeighborSwp));
					bitset_set(&mfNeighborSwp->Partitions, getDstPartition(mfTop, mfNeighborSwp, mfSwp));
				}
			} else {
				if (mfSwp->Tier == CORE_TIER) {
					mfNeighborSwp->Tier = EDGE_TIER;
					bitset_set(&mfTop->CoreLocalLinks, portp->index);
				} else if (mfSwp->Tier == EDGE_TIER) {
					mfNeighborSwp->Tier = CORE_TIER;
					bitset_set(&mfTop->EdgeLocalLinks, portp->index);
				}
			}
		}
	}
	return VSTATUS_OK;
}

static void
updateProcessorLinks(Topology_t *topop)
{
	MfTopology_t *mfTop = (MfTopology_t *)topop->routingModule->data;

	if (!sm_config.preDefTopo.enabled) {
		return;
	}

	// Add all processor ports in topology file
	LIST_ITEM *p;
	for (p=QListHead(&preDefTopology.ExpectedFIs); p != NULL; p = QListNext(&preDefTopology.ExpectedFIs, p)) {
		ExpectedNode *enodep = (ExpectedNode *)QListObj(p);
		ExpectedPort* eportp;
		int i, portIndex;
		for (i=1; i < enodep->portsSize; i++) {
			eportp = enodep->ports[i];
			if (!eportp || !eportp->elinkp) continue;

			if (eportp->elinkp->portselp1->NodeType == NI_TYPE_SWITCH) {
				portIndex = eportp->elinkp->portselp1->PortNum;
			} else if (eportp->elinkp->portselp2->NodeType == NI_TYPE_SWITCH) {
				portIndex = eportp->elinkp->portselp2->PortNum;
			} else {
				// FI to FI link?
				continue;
			}

			// TODO: This won't be in ProcessorPortMap. generateLocal for this
			//       switch won't have a valid port. is that okay??
			bitset_set(&mfTop->ProcessorLinks, portIndex);
		}
	}
}

static Status_t
_post_process_discovery(Topology_t *topop, Status_t discoveryStatus, void *context)
{
	Status_t		status = VSTATUS_OK;
	MfTopology_t	*mfTop = (MfTopology_t *)topop->routingModule->data;
	Node_t			*switchp;
	int				group, i, p;
	uint64_t		sTime, eTime;

	if (smDebugPerf) {
		vs_time_get(&sTime);
	}

	// Check if other processor ports should exist that were not
	// found during discovery.
	updateProcessorLinks(topop);

	if (bitset_nset(&mfTop->ProcessorLinks) > MAX(sm_config.mfRouting.nodesPerSwitch, sm_config.mfRouting.ioNodesPerSwitch)) {
		IB_FATAL_ERROR("_post_process_discovery: Configuration error, more processor links than configured.");
	}

	for (p=bitset_find_first_one(&mfTop->ProcessorLinks); p>=0;
		 p=bitset_find_next_one(&mfTop->ProcessorLinks, p+1)) {
		StlAddPortToPortMask(mfTop->ProcessorPortmask, p);
	}

	for (p=bitset_find_first_one(&mfTop->EdgeLocalLinks); p>=0;
		 p=bitset_find_next_one(&mfTop->EdgeLocalLinks, p+1)) {
		StlAddPortToPortMask(mfTop->EdgeLocalPortmask, p);
	}

	for (p=bitset_find_first_one(&mfTop->CoreLocalLinks); p>=0;
		 p=bitset_find_next_one(&mfTop->CoreLocalLinks, p+1)) {
		StlAddPortToPortMask(mfTop->CoreLocalPortmask, p);
	}

	for (p=bitset_find_first_one(&mfTop->GlobalLinks); p>=0;
		 p=bitset_find_next_one(&mfTop->GlobalLinks, p+1)) {
		StlAddPortToPortMask(mfTop->GlobalPortmask, p);
	}

	bitset_info_log(&mfTop->ProcessorLinks, "MF Endpoint Links");
	bitset_info_log(&mfTop->EdgeLocalLinks, "MF Edge Local Links");
	bitset_info_log(&mfTop->CoreLocalLinks, "MF Core Local Links");
	bitset_info_log(&mfTop->GlobalLinks, "MF Global Links");

	if (sm_config.mfRouting.debug) {
		for (i=0; i < MAX_STL_PORTS+1; i++) {
			if (mfTop->ProcessorPortMap[i] != 0xff) {
				IB_LOG_INFINI_INFO_FMT(__func__, "Physical port %d mapped to logical port %d",
					i, mfTop->ProcessorPortMap[i]);
			}
		}
	}

	// setup group closure
	for (group = 0; group <= mfTop->MaxGroupInUse; group++) {
		if (!bitset_test(&mfTop->GroupsInUse, group)) continue;
		int group2;
		for (group2 = group+1; group2 <= mfTop->MaxGroupInUse; group2++) {
			if (!bitset_test(&mfTop->GroupsInUse, group2)) continue;
			if (!GroupClosureTest(group, group2)) {
				bitset_set(&mfTop->GroupsMissingGlobal, group);
				bitset_set(&mfTop->GroupsMissingGlobal, group2);
				if (sm_config.mfRouting.debug)
					IB_LOG_WARN_FMT(__func__, "Megafly group %d has no connection to group %d",
						group, group2);
			}
		}

		for_all_group_switches(mfTop, switchp, group) {
			MfNode_t *mfSwp = (MfNode_t *)switchp->routingData;

			bitset_t *uplinks = (mfSwp->Tier == EDGE_TIER) ? &mfTop->EdgeLocalLinks : &mfTop->GlobalLinks;
			for (p= bitset_find_first_one(uplinks); p>0;
				 p= bitset_find_next_one(uplinks, p+1)) {

				Port_t *portp = sm_get_port(switchp, p);
				if (!sm_valid_port(portp) || portp->state <= IB_PORT_DOWN)
					continue;

				Node_t *neighborSwitchp = sm_find_node(topop, portp->nodeno);
				if (!neighborSwitchp) continue;

				MfNode_t *mfNeighborSwp = (MfNode_t *)neighborSwitchp->routingData;

				// Determine which ports are within which partitions
				if (mfSwp->Tier == CORE_TIER) {
					if (!isIoSwitch(mfSwp) || !isIoSwitch(mfNeighborSwp))
						bitset_set(&mfSwp->PartitionLinks[getDstPartition(mfTop, mfSwp, mfNeighborSwp)], p);
					continue;
				}

				for (i= bitset_find_first_one(&mfNeighborSwp->Partitions); i>=0;
					 i= bitset_find_next_one(&mfNeighborSwp->Partitions, i+1)) {
					if (sm_config.mfRouting.ioGroups) {
						if (isComputeSwitch(mfSwp)) {
 							if (mfSwp->Tier == EDGE_TIER) {
								// Compute nodes are accessible from core switches dedicated to I/O.
								// Filter these from links used exclusively for compute.
								if ((i == mfTop->ComputePartition) &&
									(bitset_nset(&mfNeighborSwp->Partitions) == 2)) {
									continue;
								}
							} else {
								// All ports participate in compute or I/O partition
								if (bitset_test(&mfSwp->Partitions, mfTop->IOPartition))
									bitset_set(&mfSwp->PartitionLinks[mfTop->IOPartition], p);
								else
									bitset_set(&mfSwp->PartitionLinks[mfTop->ComputePartition], p);
								break;
							}
						}
					}
					bitset_set(&mfSwp->PartitionLinks[i], p);
				}
			}

			// Determine closure within the group
			Node_t *toSwitchp;
			bitset_t allNextTierSwitches;
			if (!bitset_init(&sm_pool, &allNextTierSwitches, 32))  // TBD use define
				IB_FATAL_ERROR("_post_process_discovery: No memory for MF discovery setup, exiting.");

			for_all_group_switches(mfTop, toSwitchp, group) {
				MfNode_t *mfToSwp = (MfNode_t *)toSwitchp->routingData;
				if (mfSwp->Tier != mfToSwp->Tier)
					bitset_set(&allNextTierSwitches, mfToSwp->GroupSwIdx);
			}

			bitset_t *links = (mfSwp->Tier == EDGE_TIER) ?
								&mfTop->EdgeLocalLinks : &mfTop->CoreLocalLinks;
			for (p= bitset_find_first_one(links); p>0;
				 p= bitset_find_next_one(links, p+1)) {

				Port_t *portp = sm_get_port(switchp, p);
				if (!sm_valid_port(portp) || portp->state <= IB_PORT_DOWN)
					continue;

				Node_t *neighborSwitchp = sm_find_node(topop, portp->nodeno);
				if (!neighborSwitchp) continue;

				MfNode_t *mfNeighborSwp = (MfNode_t *)neighborSwitchp->routingData;

				bitset_clear(&allNextTierSwitches, mfNeighborSwp->GroupSwIdx);
			}

			mfSwp->NotConnAllNextTier = bitset_nset(&allNextTierSwitches) ? 1 : 0;
			if (mfSwp->NotConnAllNextTier)
				bitset_set(&mfTop->GroupsLocalDisruption, mfSwp->Group);

			bitset_free(&allNextTierSwitches);

			if (sm_config.mfRouting.debug) {
				if (mfSwp->NotConnAllNextTier)
					IB_LOG_INFINI_INFO_FMT(__func__,"Switch %s missing core connections", sm_nodeDescString(switchp));

				char pstr[255];
				if (mfSwp->Tier == CORE_TIER) {
					snprintf(pstr, 255, "Switch %s Partitions:", sm_nodeDescString(switchp));
					bitset_info_log(&mfSwp->Partitions, pstr);
				}
				for (i=0; i<mfSwp->NumPartitions; i++) {
					snprintf(pstr, 255, "Switch %s Partition %d links:", sm_nodeDescString(switchp), i);
					bitset_info_log(&mfSwp->PartitionLinks[i], pstr);
				}
			}
		}
	}

	if (bitset_nset(&mfTop->GroupsMissingGlobal)) {
		bitset_info_log(&mfTop->GroupsMissingGlobal, "Groups Missing Global links:");
	}

	if (bitset_nset(&mfTop->GroupsLocalDisruption)) {
		bitset_info_log(&mfTop->GroupsLocalDisruption, "Groups with local disruption:");
	}

	if (smDebugPerf) {
		vs_time_get(&eTime);
		IB_LOG_INFINI_INFO("END post_process_discovery; elapsed time(usecs)=", (int)(eTime-sTime));
	}

	return status;
}

static Status_t
_pre_process_discovery(Topology_t *topop, void **outContext)
{
	Status_t status;
	MfTopology_t *mfTop = topop->routingModule->data;
	uint8_t bitsForGroup = bitsForInteger(sm_config.mfRouting.groups+sm_config.mfRouting.ioGroups-1);
	uint8_t bitsForSwitch = bitsForSwitches();
	uint8_t bitsForHFI  = bitsForNodes();

	IB_LOG_INFINI_INFO_FMT(__func__,
			"Megafly: groups %d switchesPerGroup %d nodesPerSwitch %d",
			sm_config.mfRouting.groups, sm_config.mfRouting.switchesPerGroup,
			sm_config.mfRouting.nodesPerSwitch);
	if (sm_config.mfRouting.ioGroups)
		IB_LOG_INFINI_INFO_FMT(__func__,
			"Megafly: ioGroups %d ioSwitchesPerGroup %d ioNodesPerSwitch %d",
			sm_config.mfRouting.ioGroups, sm_config.mfRouting.ioSwitchesPerGroup,
			sm_config.mfRouting.ioNodesPerSwitch);
	IB_LOG_INFINI_INFO_FMT(__func__,
			"Megafly: bitsForGroup %d bitsForSwitch %d bitsForHFI %d",
			bitsForGroup, bitsForSwitch, bitsForHFI);

	if (!mfTop) {
		status = vs_pool_alloc(&sm_pool, sizeof(MfTopology_t), &topop->routingModule->data);
		if (status != VSTATUS_OK) {
			IB_FATAL_ERROR("_pre_process_discovery: No memory for MF routing module setup, exiting.");
		}
		mfTop = (MfTopology_t*)topop->routingModule->data;
		memset(mfTop, 0, sizeof(MfTopology_t));

		// setup processor port map on init sweep
		memset(mfTop->ProcessorPortMap, 0xff, sizeof(uint8_t)*MAX_STL_PORTS+1);
		if (sm_config.lid_strategy == LID_STRATEGY_HIERARCHICAL) {
			Port_t *sm_portp = sm_get_port(topop->node_head, sm_config.port);
			int portIndex = sm_portp->portData->portInfo.NeighborPortNum;
			int logicalPort = 1;

			if (sm_config.lid != STL_LID_RESERVED)
				logicalPort = sm_config.lid & ((1 << bitsForHFI) - 1);
			mfTop->ProcessorPortMap[portIndex] = logicalPort;
		}
	}

	if (sm_config.mfRouting.ioGroups)
		mfTop->IOPartition = 1;

	if (!bitset_init(&sm_pool, &mfTop->GlobalLinks, MAX_STL_PORTS+1) ||
		!bitset_init(&sm_pool, &mfTop->CoreLocalLinks, MAX_STL_PORTS+1) ||
		!bitset_init(&sm_pool, &mfTop->EdgeLocalLinks, MAX_STL_PORTS+1) ||
		!bitset_init(&sm_pool, &mfTop->ProcessorLinks, MAX_STL_PORTS+1)) {
		IB_FATAL_ERROR("_pre_process_discovery: No memory for MF discovery setup, exiting.");
	}

	mfTop->GroupShift = bitsForSwitch+bitsForHFI;
	mfTop->SwitchShift = bitsForHFI;
	mfTop->MaxGroup = (1 << bitsForGroup);

	mfTop->GroupMask = mfTop->MaxGroup - 1;
	mfTop->GroupMask = mfTop->GroupMask << mfTop->GroupShift;

	mfTop->SwitchMask = (1 << bitsForSwitch) - 1;
	mfTop->SwitchMask = mfTop->SwitchMask << mfTop->SwitchShift;

	mfTop->HFIMask = (1 << bitsForHFI) - 1;

	mfTop->cport = mfTop->HFIMask;

	int groupListSize = sizeof(Node_t*) * mfTop->MaxGroup;
	status = vs_pool_alloc(&sm_pool, groupListSize, (void*) &mfTop->groupHead);
	if (status != VSTATUS_OK) {
		IB_FATAL_ERROR("_pre_process_discovery: No memory for MF routing module data, exiting.");
	}
	memset(mfTop->groupHead, 0, groupListSize);

	status = vs_pool_alloc(&sm_pool, groupListSize, (void*) &mfTop->groupTail);
	if (status != VSTATUS_OK) {
		IB_FATAL_ERROR("_pre_process_discovery: No memory for MF routing module data, exiting.");
	}
	memset(mfTop->groupTail, 0, groupListSize);

	// allocate group closure
	if (!bitset_init(&sm_pool, &mfTop->GroupsMissingGlobal, mfTop->MaxGroup) ||
		!bitset_init(&sm_pool, &mfTop->GroupsLocalDisruption, mfTop->MaxGroup) ||
		!bitset_init(&sm_pool, &mfTop->GroupsInUse, mfTop->MaxGroup)) {
		IB_FATAL_ERROR("_pre_process_discovery: No memory for MF discovery setup, exiting.");
	}

	int s = (sizeof(uint32_t) * mfTop->MaxGroup * mfTop->MaxGroup / 32) + 1;
	status = vs_pool_alloc(&sm_pool, s, (void *)&mfTop->mfGroupClosure);
	if (status != VSTATUS_OK) {
		IB_LOG_ERRORRC("Failed to allocate memory for MF closure array; rc:", status);
		return status;
	}
	memset((void *)mfTop->mfGroupClosure, 0, s);

	IB_LOG_INFINI_INFO_FMT(__func__, "GroupMask 0x%x GroupShift %d SwitchMask 0x%x SwitchShift %d HFIMask 0x%x",
				mfTop->GroupMask, mfTop->GroupShift,  mfTop->SwitchMask, mfTop->SwitchShift, mfTop->HFIMask);

	if (sm_config.mfRouting.ioPartitions) {
		mfTop->GroupsInPartition = mfTop->MaxGroup / sm_config.mfRouting.ioPartitions;
		mfTop->GroupPartitionMask = mfTop->GroupMask & (mfTop->GroupMask ^ ((mfTop->GroupsInPartition-1)<<mfTop->GroupShift));
		mfTop->GroupPartitionShift = mfTop->GroupShift + bitsForInteger(mfTop->GroupsInPartition-1);
		IB_LOG_INFINI_INFO_FMT(__func__, "Partitions %d GroupPartitionMask 0x%x GroupsInPartition %d",
				sm_config.mfRouting.ioPartitions, mfTop->GroupPartitionMask, mfTop->GroupsInPartition);
	}

	return VSTATUS_OK;
}

static void
dump_link_personalities(Topology_t *topop, Node_t *switchp, bitset_t *links, const char *title) 
{
	int p;
	Node_t *nextNodep;
	Port_t *swportp, *nextPortp;

	IB_LOG_INFINI_INFO_FMT(__func__, "Dump MF Personalities - %s:", title);
	for (p = bitset_find_first_one(links); p>=0;
		 p = bitset_find_next_one(links, p+1)) {
		swportp = sm_get_port(switchp, p);
		if (!sm_valid_port(swportp) || swportp->state <= IB_PORT_DOWN)
			continue;

		// Only assign personalities to physical ports, so skip switch port 0.
		if (swportp->index == 0)
			continue;

		// Check neighbor node
		nextNodep = sm_find_node(topop, swportp->nodeno);
		if (nextNodep != NULL) {
			nextPortp = sm_get_port(nextNodep, swportp->portno);
			if (!sm_valid_port(nextPortp) || nextPortp->state <= IB_PORT_DOWN)
				continue;

			// Only dump personalities related link ports
			if ((swportp->portData->personality == PP_MEGAFLY_HFI_PORT && nextNodep->nodeInfo.NodeType != NI_TYPE_CA) ||
				(swportp->portData->personality != PP_MEGAFLY_HFI_PORT && nextNodep->nodeInfo.NodeType != NI_TYPE_SWITCH)) {
				continue;
			}

			if (nextNodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {
				IB_LOG_INFINI_INFO_FMT(__func__, "SW:%s,%s,%d,%s <-> SW:%s,%s,%d,%s",
					sm_nodeDescString(switchp), StlChipPersonalityToText(switchp->personality),
					p, StlPortPersonalityToText(swportp->portData->personality),
					sm_nodeDescString(nextNodep), StlChipPersonalityToText(nextNodep->personality),
					nextPortp->index, StlPortPersonalityToText(nextPortp->portData->personality));
			} else {
				IB_LOG_INFINI_INFO_FMT(__func__, "SW:%s,%s,%d,%s <-> HFI:%s,%d",
					sm_nodeDescString(switchp), StlChipPersonalityToText(switchp->personality),
					p, StlPortPersonalityToText(swportp->portData->personality),
					sm_nodeDescString(nextNodep), nextPortp->index);
				}
		}
	}
	IB_LOG_INFINI_INFO_FMT(__func__, "Dump MF Personalities - Completed");
}

static void
dump_switches_personalities(Topology_t * topop)
{
	MfTopology_t *mfTop = (MfTopology_t *)topop->routingModule->data;
	int group;
	Node_t	*switchp;

	// Process groups
	for (group = 0; group <= mfTop->MaxGroupInUse; group++) {
		// Process switches in the group
		for_all_group_switches(mfTop, switchp, group) {
			MfNode_t *mfSwp = (MfNode_t*)switchp->routingData;

			if (!mfSwp) continue;

			// Process Processor links
			(void)dump_link_personalities(topop, switchp, &mfTop->ProcessorLinks, "Processor Links"); 

			// Process Edge Local links
			(void)dump_link_personalities(topop, switchp, &mfTop->EdgeLocalLinks, "Edge Local Links"); 

			// Process Core (Aggregate) links
			(void)dump_link_personalities(topop, switchp, &mfTop->CoreLocalLinks, "Core (Aggregate) Links"); 

			// Process Global links
			(void)dump_link_personalities(topop, switchp, &mfTop->GlobalLinks, "Global Links"); 
		}
	}
}

static void
setPortPersonality(Topology_t *topop, Node_t *switchp, bitset_t *links, STL_PORT_PERSONALITIES personality) 
{
	int p;
	Node_t *nextNodep;
	Port_t *swportp, *nextPortp;

	for (p = bitset_find_first_one(links); p>=0;
		 p = bitset_find_next_one(links, p+1)) {
		swportp = sm_get_port(switchp, p);
		if (!sm_valid_port(swportp) || swportp->state <= IB_PORT_DOWN)
			continue;

		sm_set_sw_port_personality(swportp, PP_NONE);
		// Only assign personalities to physical ports, so skip switch port 0.
		if (swportp->index == 0)
			continue;

		// Check neighbor node
		nextNodep = sm_find_node(topop, swportp->nodeno);

		if (nextNodep != NULL) {
			nextPortp = sm_get_port(nextNodep, swportp->portno);
			if (!sm_valid_port(nextPortp) || nextPortp->state <= IB_PORT_DOWN)
				continue;

			switch (personality) {
			case PP_MEGAFLY_HFI_PORT:
				if (nextNodep->nodeInfo.NodeType == NI_TYPE_CA) {
					// Only assign personality to the switch port. HFIs do not
					// have chip and port personalities.
					sm_set_sw_port_personality(swportp, personality);
					if (sm_config.mfRouting.debug > 1) {
						IB_LOG_INFINI_INFO_FMT(__func__, "SW:%s,%s,%d,%s <-> HFI:%s,%s,%d,%s",
							sm_nodeDescString(switchp), StlChipPersonalityToText(switchp->personality),
							p, StlPortPersonalityToText(personality),
							sm_nodeDescString(nextNodep), StlChipPersonalityToText(nextNodep->personality),
							nextPortp->index, StlPortPersonalityToText(nextPortp->portData->personality));
					}
				}
				break;

			case PP_MEGAFLY_EDGE_PORT:
			case PP_MEGAFLY_AGG_LINK_PORT:
			case PP_MEGAFLY_GLOBAL_PORT:
				if (nextNodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {
					sm_set_sw_port_personality(nextPortp, personality);

					if (personality == PP_MEGAFLY_EDGE_PORT)
						sm_set_sw_port_personality(swportp, PP_MEGAFLY_AGG_LINK_PORT);
					else if (personality == PP_MEGAFLY_AGG_LINK_PORT)
						sm_set_sw_port_personality(swportp, PP_MEGAFLY_EDGE_PORT);
					else
						sm_set_sw_port_personality(swportp, PP_MEGAFLY_GLOBAL_PORT);

					if (sm_config.mfRouting.debug > 1) {
						IB_LOG_INFINI_INFO_FMT(__func__, "SW:%s,%s,%d,%s <-> SW:%s,%s,%d,%s",
							sm_nodeDescString(switchp), StlChipPersonalityToText(switchp->personality),
							p, StlPortPersonalityToText(swportp->portData->personality),
							sm_nodeDescString(nextNodep), StlChipPersonalityToText(nextNodep->personality),
							nextPortp->index, StlPortPersonalityToText(nextPortp->portData->personality));
					}
				}
				break;

			default:
				sm_set_sw_port_personality(swportp, PP_MAX);
				sm_set_sw_port_personality(nextPortp, PP_MAX);
				IB_LOG_WARN_FMT(__func__, "Invalid Megafly port personality for switch %s,%s,%d: %d,%s",
					sm_nodeDescString(switchp), StlChipPersonalityToText(switchp->personality), p,
					personality, StlPortPersonalityToText(personality));
				break;
			}
		}
	}
}

static Status_t
_init_switches_personalities(Topology_t * topop)
{
	MfTopology_t *mfTop = (MfTopology_t *)topop->routingModule->data;
	int group;
	Node_t	*switchp;

	// Process groups
	for (group = 0; group <= mfTop->MaxGroupInUse; group++) {
		// Process switches in the group
		for_all_group_switches(mfTop, switchp, group) {
			MfNode_t *mfSwp = (MfNode_t*)switchp->routingData;

			if (!mfSwp) continue;
			sm_set_sw_chip_personality(switchp,
				((mfSwp->Tier == EDGE_TIER) ? CP_MEGAFLY_EDGE_SWITCH : CP_MEGAFLY_AGG_SWITCH));

			// Process Processor links
			(void)setPortPersonality(topop, switchp, &mfTop->ProcessorLinks, PP_MEGAFLY_HFI_PORT); 

			// Process Edge Local links
			(void)setPortPersonality(topop, switchp, &mfTop->EdgeLocalLinks, PP_MEGAFLY_EDGE_PORT);

			// Process Core (Aggregate) links
			(void)setPortPersonality(topop, switchp, &mfTop->CoreLocalLinks, PP_MEGAFLY_AGG_LINK_PORT);

			// Process Global links
			(void)setPortPersonality(topop, switchp, &mfTop->GlobalLinks, PP_MEGAFLY_GLOBAL_PORT); 
		}
	}

	if (sm_config.mfRouting.debug) {
		(void)dump_switches_personalities(topop);
	}

	return VSTATUS_OK;
}


/////////////////////////////////////////////////////////////////////////////////////////////////////
//
//	RM utilities create/delete
//
static void
_delete_node(Node_t* switchp)
{
	MfNode_t		*mfSwp;
	int				i;

	if (!switchp->routingData) return;

	mfSwp = (MfNode_t*)switchp->routingData;
	bitset_free(&mfSwp->Groups);
	bitset_free(&mfSwp->Partitions);
	for (i=0; i<mfSwp->NumPartitions; i++)
		bitset_free(&mfSwp->PartitionLinks[i]);
	(void) vs_pool_free(&sm_pool, mfSwp->PartitionLinks);
	(void) vs_pool_free(&sm_pool, switchp->routingData);
	switchp->routingData = NULL;
}

static Status_t
_copy(struct _RoutingModule * dest, const struct _RoutingModule * src)
{
	Status_t status;
	MfTopology_t* srcMfTop = (MfTopology_t*)src->data;
	MfTopology_t* destMfTop;

	memcpy(dest, src, sizeof(RoutingModule_t));
	dest->data = NULL;

	if (!srcMfTop) return VSTATUS_OK;

	status = vs_pool_alloc(&sm_pool, sizeof(MfTopology_t), &dest->data);
	if (status != VSTATUS_OK) {
		IB_FATAL_ERROR("_copy: No memory for MF routing module copy, exiting.");
	}
	destMfTop = (MfTopology_t*)dest->data;
	memset(destMfTop, 0, sizeof(MfTopology_t));

	// Only copy processor port map
	memcpy(destMfTop->ProcessorPortMap, srcMfTop->ProcessorPortMap, sizeof(uint8_t)*MAX_STL_PORTS+1);

	return VSTATUS_OK;
}

static Status_t
_release(RoutingModule_t * rm)
{
	MfTopology_t	*mfTop = (MfTopology_t *)rm->data;

	if (!mfTop)
		return VSTATUS_OK;

	if (mfTop->mfGroupClosure) {
		vs_pool_free(&sm_pool, (void*)mfTop->mfGroupClosure);
		mfTop->mfGroupClosure = NULL;
	}

	if (mfTop->groupHead) {
		vs_pool_free(&sm_pool, (void*)mfTop->groupHead);
		mfTop->groupHead = NULL;
	}

	if (mfTop->groupTail) {
		vs_pool_free(&sm_pool, (void*)mfTop->groupTail);
		mfTop->groupTail = NULL;
	}

	bitset_free(&mfTop->GroupsMissingGlobal);
	bitset_free(&mfTop->GroupsLocalDisruption);
	bitset_free(&mfTop->GroupsInUse);

	bitset_free(&mfTop->CoreLocalLinks);
	bitset_free(&mfTop->EdgeLocalLinks);
	bitset_free(&mfTop->ProcessorLinks);
	bitset_free(&mfTop->GlobalLinks);

	vs_pool_free(&sm_pool, (void *)mfTop);
	rm->data = NULL;

	return VSTATUS_OK;
}

static Status_t
_process_xml_config(void)
{
	if ( (sm_config.mfRouting.groups == 0) ||
			(sm_config.mfRouting.switchesPerGroup == 0) ||
			(sm_config.mfRouting.nodesPerSwitch == 0) ) {
		IB_LOG_ERROR_FMT(__func__,
			"Sm routing algorithm megafly requires Groups, SwitchesPerGroup, and NodesPerSwitch to be defined");
		return VSTATUS_BAD;
	}

	if (sm_config.mfRouting.ioGroups) {
		if (!sm_config.mfRouting.ioSwitchesPerGroup || !sm_config.mfRouting.ioNodesPerSwitch) {
			IB_LOG_ERROR_FMT(__func__,
				"Sm routing algorithm megafly has IOGroups defined, requires configuring IOSwitchesPerGroups and IONodesPerSwitch");
			return VSTATUS_BAD;
		}
	} else {
		if (sm_config.mfRouting.ioSwitchesPerGroup || sm_config.mfRouting.ioNodesPerSwitch) {
			IB_LOG_WARN_FMT(__func__,
				"Sm routing algorithm megafly has no IOGroups defined, ignoring IOSwitchesPerGroup and IONodesPerSwitch");
			sm_config.mfRouting.ioSwitchesPerGroup = sm_config.mfRouting.ioNodesPerSwitch = 0;
		}
	}

	if (sm_config.mfRouting.routeTableFactor == 0) {
		IB_LOG_WARN_FMT(__func__,
			"Sm routing algorithm megafly requires RouteTableFactor to be non-zero. Setting to 1");
		sm_config.mfRouting.routeTableFactor = 1;
	}
	return VSTATUS_OK;
}

static Status_t
_make_routing_module(RoutingModule_t * rm)
{
	rm->name = "megafly";
	rm->funcs.routing_mode = sm_routing_func_routing_mode_hierarchical;
	rm->funcs.pre_process_discovery = _pre_process_discovery;
	rm->funcs.discover_node_port = _discover_node_port;
	rm->funcs.post_process_discovery = _post_process_discovery;
	rm->funcs.get_hierarchical_lid = _get_hierarchical_lid;
	rm->funcs.get_hierarchical_selects = _get_hierarchical_selects;
	rm->funcs.override_in_use = sm_routing_func_true;
	rm->funcs.fill_stl_switch_telemetry_exchange = _fill_stl_switch_telemetry_exchange;
	rm->funcs.requires_dr = _requires_dr;
	rm->funcs.copy_routing = sm_routing_func_copy_routing_hfts;
	rm->funcs.setup_xft = _setup_xft;
	rm->funcs.num_routing_scs = _num_routing_scs;
	rm->funcs.select_scsc_map = _select_scsc_map;
	rm->funcs.mcast_isolation_required = sm_routing_func_true;
	rm->funcs.assign_scs_to_sls = sm_routing_func_assign_scs_to_sls_nonfixedmap;
	rm->funcs.needs_routing_recalc = sm_routing_func_needs_routing_recalc_false;
	rm->funcs.can_send_partial_routes = sm_routing_func_false;
	rm->funcs.init_switch_routing = _init_switch_hfts;
	rm->funcs.write_minimal_routes = sm_routing_func_write_minimal_hft_blocks;
	rm->funcs.write_full_routes_LR = sm_routing_func_write_full_hfts_LR;
	rm->funcs.route_old_switch = sm_routing_route_old_switch_hft;
	rm->funcs.handle_fabric_change = _handle_fabric_change;
	rm->funcs.delete_node = _delete_node;
	rm->release = _release;
	rm->copy = _copy;
	rm->funcs.process_xml_config = _process_xml_config;
	rm->funcs.init_switches_personalities = _init_switches_personalities;

	return VSTATUS_OK;
}

Status_t
sm_mf_init(void)
{
	return sm_routing_addModuleFac("megafly", _make_routing_module);
}

