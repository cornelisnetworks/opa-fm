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
#include "sm_df.h"
#include "sm_qos.h"

// First number in nodeDesc assumed to be the DF Group
static inline int
GetGroup(Topology_t * topop, Node_t *switchp, int* swIdx)
{
	if (sm_config.lid_strategy == LID_STRATEGY_TOPOLOGY) {
		// Get group from LID assigned via topology file
		DfTopology_t	*dfTop = (DfTopology_t *)topop->routingModule->data;
		Port_t *swportp = sm_get_port(switchp, 0);
		if (sm_valid_port(swportp)) {
			*swIdx = (swportp->portData->lid &  dfTop->SwitchMask) >> dfTop->SwitchShift;
			return (swportp->portData->lid & dfTop->GroupMask) >> dfTop->GroupShift;
		}
		return 0;
	}

	// Parse group from nodeDesc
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
AddSwitchToGroup(Topology_t * topop, Node_t * switchp, int group, int swIdx)
{
	DfTopology_t	*dfTop = (DfTopology_t *)topop->routingModule->data;
	DfNode_t		*dfSwp;
	Status_t		status = VSTATUS_OK;

	if (switchp->routingData == NULL) {
		status = vs_pool_alloc(&sm_pool, sizeof(DfNode_t), &switchp->routingData);
		if (status != VSTATUS_OK) {
			IB_LOG_ERRORRC("AddSwitchToGroup: Failed to allocate storage for DF node structure; rc:", status);
			return status;
		}

		memset(switchp->routingData, 0, sizeof(DfNode_t));
		((DfNode_t*)switchp->routingData)->switchp = switchp;
	}

	dfSwp = (DfNode_t*)switchp->routingData;
	dfSwp->Group = group;
	dfSwp->GroupSwIdx = swIdx;

	if (dfTop->group_tail[group] == NULL) {
		dfTop->group_head[group] = switchp;
		dfTop->group_tail[group] = switchp;
		switchp->sw_next = NULL;
		switchp->sw_prev = NULL;
	} else {
		// Switch index within group based on discovery order.
		switchp->sw_next = NULL;
		switchp->sw_prev = dfTop->group_tail[group];
		dfTop->group_tail[group]->sw_next = switchp;
		dfTop->group_tail[group] = switchp;
	}

	return VSTATUS_OK;
}

static Status_t
queueSwitch(Topology_t *topop, Node_t *nodep)
{
	int	group = -1;
	int swIdx = -1;

	if (nodep->nodeInfo.NodeType != NI_TYPE_SWITCH)
		return VSTATUS_OK;

	group = GetGroup(topop, nodep, &swIdx);
	if (group == -1) {
		IB_LOG_ERROR_FMT(__func__, "Switch %s cannot discern group", sm_nodeDescString(nodep));
		return VSTATUS_BAD;
	}

	if (swIdx == -1) {
		IB_LOG_ERROR_FMT(__func__, "Switch %s cannot discern group switch index", sm_nodeDescString(nodep));
		return VSTATUS_BAD;
	}

	if (group == 0) {
		IB_LOG_ERROR_FMT(__func__, "Switch %s, group cannot be zero", sm_nodeDescString(nodep));
		return VSTATUS_BAD;
	}

	if (group > sm_config.dfRouting.groups) {
		IB_LOG_ERROR_FMT(__func__, "Group %d exceeds configured group count of %d", group, sm_config.dfRouting.groups);
		return VSTATUS_BAD;
	}

	AddSwitchToGroup(topop, nodep, group, swIdx);
	return VSTATUS_OK;
}

static STL_LID
_get_hierarchical_lid(Topology_t *topop, Node_t * nodep, const Port_t* portp)
{
	STL_LID			lid = STL_LID_RESERVED;
	DfTopology_t	*dfTop = (DfTopology_t *)topop->routingModule->data;
	DfNode_t		*dfSwp;
	int				groupShift, switchShift;

	switchShift = dfTop ? dfTop->SwitchShift : bitsForInteger(sm_config.dfRouting.nodesPerSwitch);
	groupShift = dfTop ? dfTop->GroupShift : bitsForInteger(sm_config.dfRouting.switchesPerGroup-1) + switchShift;

	if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {
		if (!nodep->routingData &&
			queueSwitch(topop, nodep) != VSTATUS_OK) {
			return lid;
		}

		dfSwp = (DfNode_t*)nodep->routingData;
		return (dfSwp->Group<<groupShift) | (dfSwp->GroupSwIdx<<switchShift);
	}

	Node_t *swp = sm_find_node(sm_topop, portp->nodeno);
	if (!swp) {
		// Neighbor not yet known.  If this is HSM, pick up the LID from config.
		if (nodep->index == 0 && portp->index == sm_config.port &&
			sm_config.lid != STL_LID_RESERVED) {
			lid = sm_config.lid;
		} else {
			IB_LOG_ERROR_FMT( __func__,
					"Failed to find neighbor node %d from NodeGUID "FMT_U64" Port %d"FMT_PN", please configure SM LID",
					portp->nodeno, nodep->nodeInfo.NodeGUID, portp->index, sm_GetLogPortName(portp));
		}

	} else if (swp->nodeInfo.NodeType == NI_TYPE_SWITCH) {
		dfSwp = (DfNode_t*)swp->routingData;
		lid = (dfSwp->Group<<groupShift) | (dfSwp->GroupSwIdx<<switchShift) | portp->portno;
	}

	return lid;
}

static inline void
get_oportSelect(HFT_SELECT_DATA* sel)
{
	sel->s.RC		= DF_RC_BITS;
	sel->s.VLLevel	= DF_VL_BITS;
	sel->s.AtTarget = SEL_LOCAL_MIN | SEL_LOCAL_NMIN;	// At group for local min and local nonMin
	sel->s.XBit0	= SEL_LOCAL_NMIN;					// "At Root" in local nonMin
	sel->s.XBit1	= SEL_LOCAL_NMIN;
}

static Status_t
_get_hierarchical_selects(Topology_t * topop, Node_t* switchp, HFT_SELECT_DATA* oportSelectMask,
			int* numEntries, STL_HFT_SELECT **hftSelects)
{
	STL_HFT_SELECT *sel;

	if (vs_pool_alloc(&sm_pool, sizeof(STL_HFT_SELECT)*DF_SELECT_NUM, (void *) &sel) != VSTATUS_OK)
		return VSTATUS_BAD;

	memset(sel, 0, sizeof(STL_HFT_SELECT)*DF_SELECT_NUM);

	*numEntries = DF_SELECT_NUM;

	get_oportSelect(oportSelectMask);

	// Minimal Routing (RC=000)
	sel[0].Mask.s.RC			= DF_RC_NMIN | DF_RC_ADAPTIVE;
	sel[0].Mask.s.AtTarget		= SEL_LOCAL_MIN;					// At group
	sel[0].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[0].Action				= HFT_SEL_1MIN_TBL0;				// oport0 from LMIN

	sel[1].Mask.s.RC			= DF_RC_NMIN | DF_RC_ADAPTIVE;
	sel[1].Mask.s.AtTarget		= SEL_LOCAL_MIN;					// Not at group
	sel[1].Action				= HFT_SEL_1MIN_TBL2;				// oport0 from GMIN

	// Adaptive Minimal Routing (RC=100)
	sel[2].Mask.s.RC			= DF_RC_BITS;
	sel[2].Compare.s.RC			= DF_RC_ADAPTIVE;
	sel[2].Mask.s.AtTarget		= SEL_LOCAL_MIN;					// At group
	sel[2].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[2].Action				= HFT_SEL_2MIN_TBL0;				// oport0/1 from LMIN

	sel[3].Mask.s.RC			= DF_RC_BITS;
	sel[3].Compare.s.RC			= DF_RC_ADAPTIVE;
	sel[3].Mask.s.AtTarget		= SEL_LOCAL_MIN;					// Not at group
	sel[3].Action				= HFT_SEL_2MIN_TBL2;				// oport0/1 from GMIN

	// Det Non-Minimal (RC=001)
	sel[4].Mask.s.RC			= DF_RC_NMIN | DF_RC_ADAPTIVE;
	sel[4].Compare.s.RC			= DF_RC_NMIN;
	sel[4].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL_NMIN;	// At group and sw
	sel[4].Compare.s.AtTarget	= SEL_LOCAL_MIN | SEL_LOCAL_NMIN;
	sel[4].Action				= HFT_SEL_1NMIN_TBL0;				// oport2 from LMIN

	sel[5].Mask.s.RC			= DF_RC_NMIN | DF_RC_ADAPTIVE;
	sel[5].Compare.s.RC			= DF_RC_NMIN;						// At group, not sw
	sel[5].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL_NMIN;
	sel[5].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[5].Mask.s.VLLevel		= 0x2;								// VL level 0x
	sel[5].Mask.s.XBit0			= SEL_LOCAL_NMIN;					// Not at root
	sel[5].Action				= HFT_SEL_1NMIN_TBL1;				// oport2 from LNON

	sel[6].Mask.s.RC			= DF_RC_NMIN | DF_RC_ADAPTIVE;
	sel[6].Compare.s.RC			= DF_RC_NMIN;
	sel[6].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL_NMIN;	// At group, not sw
	sel[6].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[6].Mask.s.VLLevel		= 0x2;								// VL level 0x
	sel[6].Mask.s.XBit0			= SEL_LOCAL_NMIN;
	sel[6].Compare.s.XBit0		= SEL_LOCAL_NMIN;					// At root
	sel[6].ScExt				= SCEXT_OPORT_LOW;					// oport2 SCSC Ext
	sel[6].Action				= HFT_SEL_1NMIN_TBL0;				// oport2 from LMIN

	sel[7].Mask.s.RC			= DF_RC_NMIN | DF_RC_ADAPTIVE;
	sel[7].Compare.s.RC			= DF_RC_NMIN;
	sel[7].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL_NMIN;	// At Group, not sw
	sel[7].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[7].Mask.s.VLLevel		= 0x2;								// VL Level 1x
	sel[7].Compare.s.VLLevel	= 0x2;
	sel[7].Action				= HFT_SEL_1NMIN_TBL0;				// oport2 from LMIN

	sel[8].Mask.s.RC			= DF_RC_NMIN | DF_RC_ADAPTIVE;
	sel[8].Compare.s.RC			= DF_RC_NMIN;
	sel[8].Mask.s.AtTarget		= SEL_LOCAL_MIN;					// Not at group
	sel[8].Mask.s.VLLevel		= DF_VL_BITS;						// VL level 00
	sel[8].Action				= HFT_SEL_1NMIN_TBL3;				// oport2 from GNON

	sel[9].Mask.s.RC			= DF_RC_NMIN | DF_RC_ADAPTIVE;
	sel[9].Compare.s.RC			= DF_RC_NMIN;
	sel[9].Mask.s.AtTarget		= SEL_LOCAL_MIN;					// Not at group
	sel[9].Mask.s.VLLevel		= DF_VL_BITS;
	sel[9].Compare.s.VLLevel	= 0x1;								// VL Level 01
	sel[9].Mask.s.XBit0			= SEL_LOCAL_NMIN;					// Not at root
	sel[9].Action				= HFT_SEL_1NMIN_TBL1;				// oport2 from LNON

	sel[10].Mask.s.RC			= DF_RC_NMIN | DF_RC_ADAPTIVE;
	sel[10].Compare.s.RC		= DF_RC_NMIN;
	sel[10].Mask.s.AtTarget		= SEL_LOCAL_MIN;					// Not at group
	sel[10].Mask.s.VLLevel		= DF_VL_BITS;
	sel[10].Compare.s.VLLevel	= 0x1;								// VL Level 01
	sel[10].Mask.s.XBit0		= SEL_LOCAL_NMIN;
	sel[10].Compare.s.XBit0		= SEL_LOCAL_NMIN;					// At root
	sel[10].ScExt				= SCEXT_OPORT_LOW;					// SCSC Ext
	sel[10].Action				= HFT_SEL_1NMIN_TBL4;				// oport2 from GMIN-FULL

	sel[11].Mask.s.RC			= DF_RC_NMIN | DF_RC_ADAPTIVE;
	sel[11].Compare.s.RC		= DF_RC_NMIN;
	sel[11].Mask.s.AtTarget		= SEL_LOCAL_MIN;					// Not at group
	sel[11].Mask.s.VLLevel		= DF_VL_BITS;
	sel[11].Compare.s.VLLevel	= 0x2;								// VL Level 10
	sel[11].Action				= HFT_SEL_1NMIN_TBL2;				// oport2 from GMIN-R

	// ADT Non-Minimal (RC=101)
	sel[12].Mask.s.RC			= DF_RC_BITS;
	sel[12].Compare.s.RC		= DF_RC_ADAPTIVE | DF_RC_NMIN;
	sel[12].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL_NMIN;
	sel[12].Compare.s.AtTarget	= SEL_LOCAL_MIN | SEL_LOCAL_NMIN;	// At group and sw
	sel[12].Action				= HFT_SEL_2NMIN_TBL0;				// oport2/3 from LMIN

	sel[13].Mask.s.RC			= DF_RC_BITS;
	sel[13].Compare.s.RC		= DF_RC_ADAPTIVE | DF_RC_NMIN;
	sel[13].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL_NMIN;	// At group, not sw
	sel[13].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[13].Mask.s.VLLevel		= 0x2;								// VL Level 0x
	sel[13].Mask.s.XBit0		= SEL_LOCAL_NMIN;					// Not at root
	sel[13].Mask.s.XBit1		= SEL_LOCAL_NMIN;
	sel[13].Action				= HFT_SEL_2NMIN_TBL1;				// oport2/3 from LNON

	sel[14].Mask.s.RC			= DF_RC_BITS;
	sel[14].Compare.s.RC		= DF_RC_ADAPTIVE | DF_RC_NMIN;
	sel[14].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL_NMIN;	// At group, not sw
	sel[14].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[14].Mask.s.VLLevel		= 0x2;								// VL Level 0x
	sel[14].Mask.s.XBit0		= SEL_LOCAL_NMIN;
	sel[14].Mask.s.XBit1		= SEL_LOCAL_NMIN;
	sel[14].Compare.s.XBit0		= SEL_LOCAL_NMIN;					// At root oport0
	sel[14].ScExt				= SCEXT_OPORT_LOW;
	sel[14].Action				= HFT_SEL_2NMIN_TBL0_1;				// oport2 LMIN, oport3 LNON

	sel[15].Mask.s.RC			= DF_RC_BITS;
	sel[15].Compare.s.RC		= DF_RC_ADAPTIVE | DF_RC_NMIN;
	sel[15].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL_NMIN;	// At group, not sw
	sel[15].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[15].Mask.s.VLLevel		= 0x2;								// VL Level 0x
	sel[15].Mask.s.XBit0		= SEL_LOCAL_NMIN;
	sel[15].Mask.s.XBit1		= SEL_LOCAL_NMIN;
	sel[15].Compare.s.XBit1		= SEL_LOCAL_NMIN;					// At root oport1
	sel[15].ScExt				= SCEXT_OPORT_HIGH;
	sel[15].Action				= HFT_SEL_2NMIN_TBL1_0;				// oport2 LNON, oport3 LMIN

	sel[16].Mask.s.RC			= DF_RC_BITS;
	sel[16].Compare.s.RC		= DF_RC_ADAPTIVE | DF_RC_NMIN;
	sel[16].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL_NMIN;	// At group, not sw
	sel[16].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[16].Mask.s.VLLevel		= 0x2;								// VL Level 0x
	sel[16].Mask.s.XBit0		= SEL_LOCAL_NMIN;
	sel[16].Mask.s.XBit1		= SEL_LOCAL_NMIN;
	sel[16].Compare.s.XBit0		= SEL_LOCAL_NMIN;					// At root both
	sel[16].Compare.s.XBit1		= SEL_LOCAL_NMIN;
	sel[16].ScExt				= SCEXT_OPORT_HIGH | SCEXT_OPORT_LOW;
	sel[16].Action				= HFT_SEL_2NMIN_TBL0;				// oport2/3 from LMIN

	sel[17].Mask.s.RC			= DF_RC_BITS;
	sel[17].Compare.s.RC		= DF_RC_ADAPTIVE | DF_RC_NMIN;
	sel[17].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL_NMIN;	// At group, not sw
	sel[17].Compare.s.AtTarget	= SEL_LOCAL_MIN;
	sel[17].Mask.s.VLLevel		= 0x2;
	sel[17].Compare.s.VLLevel	= 0x2;								// VL Level 1x
	sel[17].Action				= HFT_SEL_2NMIN_TBL0;				// oport2/3 from LMIN

	sel[18].Mask.s.RC			= DF_RC_BITS;
	sel[18].Compare.s.RC		= DF_RC_ADAPTIVE | DF_RC_NMIN;
	sel[18].Mask.s.AtTarget		= SEL_LOCAL_MIN;					// Not at group
	sel[18].Mask.s.VLLevel		= DF_VL_BITS;						// VL Level 00
	sel[18].Action				= HFT_SEL_2NMIN_TBL3;				// oport2/3 from GNON

	sel[19].Mask.s.RC			= DF_RC_BITS;
	sel[19].Compare.s.RC		= DF_RC_ADAPTIVE | DF_RC_NMIN;
	sel[19].Mask.s.AtTarget		= SEL_LOCAL_MIN;					// Not at group
	sel[19].Mask.s.VLLevel		= DF_VL_BITS;
	sel[19].Compare.s.VLLevel	= 0x1;								// VL Level 0x
	sel[19].Mask.s.XBit0		= SEL_LOCAL_NMIN;
	sel[19].Mask.s.XBit1		= SEL_LOCAL_NMIN;
	sel[19].Action				= HFT_SEL_2NMIN_TBL1;				// oport2/3 from LNON

	sel[20].Mask.s.RC			= DF_RC_BITS;
	sel[20].Compare.s.RC		= DF_RC_ADAPTIVE | DF_RC_NMIN;
	sel[20].Mask.s.AtTarget		= SEL_LOCAL_MIN;					// Not at group
	sel[20].Mask.s.VLLevel		= DF_VL_BITS;
	sel[20].Compare.s.VLLevel	= 0x1;								// VL Level 0x
	sel[20].Mask.s.XBit0		= SEL_LOCAL_NMIN;
	sel[20].Mask.s.XBit1		= SEL_LOCAL_NMIN;
	sel[20].Compare.s.XBit0		= SEL_LOCAL_NMIN;					// At root oport2
	sel[20].ScExt				= SCEXT_OPORT_LOW;
	sel[20].Action				= HFT_SEL_2NMIN_TBL4_1;				// GMIN-F oport2/LNON oport3

	sel[21].Mask.s.RC			= DF_RC_BITS;
	sel[21].Compare.s.RC		= DF_RC_ADAPTIVE | DF_RC_NMIN;
	sel[21].Mask.s.AtTarget		= SEL_LOCAL_MIN;					// Not at group
	sel[21].Mask.s.VLLevel		= DF_VL_BITS;
	sel[21].Compare.s.VLLevel	= 0x1;								// VL Level 0x
	sel[21].Mask.s.XBit0		= SEL_LOCAL_NMIN;
	sel[21].Mask.s.XBit1		= SEL_LOCAL_NMIN;
	sel[21].Compare.s.XBit1		= SEL_LOCAL_NMIN;					// At root oport3
	sel[21].ScExt				= SCEXT_OPORT_HIGH;
	sel[21].Action				= HFT_SEL_2NMIN_TBL1_4;				// LNON oport2/GMIN-F oport3

	sel[22].Mask.s.RC			= DF_RC_BITS;
	sel[22].Compare.s.RC		= DF_RC_ADAPTIVE | DF_RC_NMIN;
	sel[22].Mask.s.AtTarget		= SEL_LOCAL_MIN;					// Not at group
	sel[22].Mask.s.VLLevel		= DF_VL_BITS;
	sel[22].Compare.s.VLLevel	= 0x1;								// VL Level 0x
	sel[22].Mask.s.XBit0		= SEL_LOCAL_NMIN;
	sel[22].Mask.s.XBit1		= SEL_LOCAL_NMIN;
	sel[22].Compare.s.XBit0		= SEL_LOCAL_NMIN;					// Both at root
	sel[22].Compare.s.XBit1		= SEL_LOCAL_NMIN;
	sel[22].ScExt				= SCEXT_OPORT_HIGH | SCEXT_OPORT_LOW;
	sel[22].Action				= HFT_SEL_2NMIN_TBL4;				// oport2/3 from GMIN-F

	sel[23].Mask.s.RC			= DF_RC_BITS;
	sel[23].Compare.s.RC		= DF_RC_ADAPTIVE | DF_RC_NMIN;
	sel[23].Mask.s.AtTarget		= SEL_LOCAL_MIN;					// Not at group
	sel[23].Mask.s.VLLevel		= 0x2;
	sel[23].Compare.s.VLLevel	= 0x2;								// VL Level 1x
	sel[23].Action				= HFT_SEL_2NMIN_TBL2;				// oport2/3 from GMIN-R

	// Biased ADT Non-Minimal (RC=110)
	sel[24].Mask.s.RC			= DF_RC_BITS;
	sel[24].Compare.s.RC		= DF_RC_BIAS | DF_RC_ADAPTIVE;
	sel[24].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL_NMIN;	// At group and sw
	sel[24].Compare.s.AtTarget	= SEL_LOCAL_MIN | SEL_LOCAL_NMIN;
	sel[24].Action				= HFT_SEL_2MIN_TBL0;				// oport0/1 from LMIN

	sel[25].Mask.s.RC			= DF_RC_BITS;
	sel[25].Compare.s.RC		= DF_RC_BIAS | DF_RC_ADAPTIVE;
	sel[25].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL_NMIN;
	sel[25].Compare.s.AtTarget	= SEL_LOCAL_MIN;					// At group, not sw
	sel[25].Mask.s.VLLevel		= 0x2;								// VL Level 0x
	sel[25].Mask.s.XBit0		= SEL_LOCAL_NMIN;
	sel[25].Mask.s.XBit1		= SEL_LOCAL_NMIN;					// Not at root
	sel[25].Action				= HFT_SEL_2MIN0_2NMIN1;				// oport0/1 from LMIN, oport2/3 from LNON

	sel[26].Mask.s.RC			= DF_RC_BITS;
	sel[26].Compare.s.RC		= DF_RC_BIAS | DF_RC_ADAPTIVE;
	sel[26].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL_NMIN;
	sel[26].Compare.s.AtTarget	= SEL_LOCAL_MIN;					// At group, not sw
	sel[26].Mask.s.VLLevel		= 0x2;								// VL Level 0x
	sel[26].Mask.s.XBit0		= SEL_LOCAL_NMIN;
	sel[26].Mask.s.XBit1		= SEL_LOCAL_NMIN;
	sel[26].Compare.s.XBit0		= SEL_LOCAL_NMIN;					// At root oport2
	sel[26].ScExt				= SCEXT_OPORT_LOW;
	sel[26].Action				= HFT_SEL_2NMIN_TBL0_1;				// LMIN oport2, LNON oport3

	sel[27].Mask.s.RC			= DF_RC_BITS;
	sel[27].Compare.s.RC		= DF_RC_BIAS | DF_RC_ADAPTIVE;
	sel[27].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL_NMIN;
	sel[27].Compare.s.AtTarget	= SEL_LOCAL_MIN;					// At group, not sw
	sel[27].Mask.s.VLLevel		= 0x2;								// VL Level 0x
	sel[27].Mask.s.XBit0		= SEL_LOCAL_NMIN;
	sel[27].Mask.s.XBit1		= SEL_LOCAL_NMIN;					// At root oport3
	sel[27].Compare.s.XBit1		= SEL_LOCAL_NMIN;
	sel[27].ScExt				= SCEXT_OPORT_HIGH;
	sel[27].Action				= HFT_SEL_2NMIN_TBL1_0;				// LNON oport2, LMIN oport3

	sel[28].Mask.s.RC			= DF_RC_BITS;
	sel[28].Compare.s.RC		= DF_RC_BIAS | DF_RC_ADAPTIVE;
	sel[28].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL_NMIN;
	sel[28].Compare.s.AtTarget	= SEL_LOCAL_MIN;					// At group, not sw
	sel[28].Mask.s.VLLevel		= 0x2;								// VL Level 0x
	sel[28].Mask.s.XBit0		= SEL_LOCAL_NMIN;
	sel[28].Mask.s.XBit1		= SEL_LOCAL_NMIN;
	sel[28].Compare.s.XBit0		= SEL_LOCAL_NMIN;					// Both at root
	sel[28].Compare.s.XBit1		= SEL_LOCAL_NMIN;
	sel[28].ScExt				= SCEXT_OPORT_HIGH | SCEXT_OPORT_LOW;
	sel[28].Action				= HFT_SEL_2NMIN_TBL0;				// oport2/3 LMIN

	sel[29].Mask.s.RC			= DF_RC_BITS;
	sel[29].Compare.s.RC		= DF_RC_BIAS | DF_RC_ADAPTIVE;
	sel[29].Mask.s.AtTarget		= SEL_LOCAL_MIN | SEL_LOCAL_NMIN;
	sel[29].Compare.s.AtTarget	= SEL_LOCAL_MIN;					// At group, not sw
	sel[29].Mask.s.VLLevel		= 0x2;
	sel[29].Compare.s.VLLevel	= 0x2;								// VL Level 1x
	sel[29].Action				= HFT_SEL_2MIN_TBL0;				// oport0/1 LMIN

	sel[30].Mask.s.RC			= DF_RC_BITS;
	sel[30].Compare.s.RC		= DF_RC_BIAS | DF_RC_ADAPTIVE;
	sel[30].Mask.s.AtTarget		= SEL_LOCAL_MIN;					// Not at group
	sel[30].Mask.s.VLLevel		= DF_VL_BITS;						// VL Level 00
	sel[30].Action				= HFT_SEL_2MIN2_2NMIN3;				// oport0/1 from GMIN-R, oport2/3 GNON

	sel[31].Mask.s.RC			= DF_RC_BITS;
	sel[31].Compare.s.RC		= DF_RC_BIAS | DF_RC_ADAPTIVE;
	sel[31].Mask.s.AtTarget		= SEL_LOCAL_MIN;					// Not at group
	sel[31].Mask.s.VLLevel		= DF_VL_BITS;
	sel[31].Compare.s.VLLevel	= 0x1;								// VL Level 01
	sel[31].Mask.s.XBit0		= SEL_LOCAL_NMIN;
	sel[31].Mask.s.XBit1		= SEL_LOCAL_NMIN;					// Not at root
	sel[31].Action				= HFT_SEL_2MIN4_2NMIN1;				// oport0/1 from GMIN-F, oport2/3 LNON

	sel[32].Mask.s.RC			= DF_RC_BITS;
	sel[32].Compare.s.RC		= DF_RC_BIAS | DF_RC_ADAPTIVE;
	sel[32].Mask.s.AtTarget		= SEL_LOCAL_MIN;					// Not at group
	sel[32].Mask.s.VLLevel		= DF_VL_BITS;
	sel[32].Compare.s.VLLevel	= 0x1;								// VL Level 01
	sel[32].Mask.s.XBit0		= SEL_LOCAL_NMIN;
	sel[32].Mask.s.XBit1		= SEL_LOCAL_NMIN;
	sel[32].Compare.s.XBit0		= SEL_LOCAL_NMIN;					// At root oport2
	sel[32].ScExt				= SCEXT_OPORT_LOW;
	sel[32].Action				= HFT_SEL_2NMIN_TBL4_1;				// oport2 GMIN-F, oport3 LNON

	sel[33].Mask.s.RC			= DF_RC_BITS;
	sel[33].Compare.s.RC		= DF_RC_BIAS | DF_RC_ADAPTIVE;
	sel[33].Mask.s.AtTarget		= SEL_LOCAL_MIN;					// Not at group
	sel[33].Mask.s.VLLevel		= DF_VL_BITS;
	sel[33].Compare.s.VLLevel	= 0x1;								// VL Level 01
	sel[33].Mask.s.XBit0		= SEL_LOCAL_NMIN;
	sel[33].Mask.s.XBit1		= SEL_LOCAL_NMIN;
	sel[33].Compare.s.XBit1		= SEL_LOCAL_NMIN;					// At root oport3
	sel[33].ScExt				= SCEXT_OPORT_HIGH;
	sel[33].Action				= HFT_SEL_2NMIN_TBL1_4;				// oport1 LNON, oport3 GMIN-F

	sel[34].Mask.s.RC			= DF_RC_BITS;
	sel[34].Compare.s.RC		= DF_RC_BIAS | DF_RC_ADAPTIVE;
	sel[34].Mask.s.AtTarget		= SEL_LOCAL_MIN;					// Not at group
	sel[34].Mask.s.VLLevel		= DF_VL_BITS;
	sel[34].Compare.s.VLLevel	= 0x1;								// VL Level 01
	sel[34].Mask.s.XBit0		= SEL_LOCAL_NMIN;
	sel[34].Mask.s.XBit1		= SEL_LOCAL_NMIN;
	sel[34].Compare.s.XBit0		= SEL_LOCAL_NMIN;					// Both at root
	sel[34].Compare.s.XBit1		= SEL_LOCAL_NMIN;
	sel[34].ScExt				= SCEXT_OPORT_HIGH | SCEXT_OPORT_LOW;
	sel[34].Action				= HFT_SEL_2NMIN_TBL4;				// oport2/3 GMIN-F

	sel[35].Mask.s.RC			= DF_RC_BITS;
	sel[35].Compare.s.RC		= DF_RC_BIAS | DF_RC_ADAPTIVE;
	sel[35].Mask.s.AtTarget		= SEL_LOCAL_MIN;					// Not at group
	sel[35].Mask.s.VLLevel		= DF_VL_BITS;
	sel[35].Compare.s.VLLevel	= 0x2;								// VL Level 1x
	sel[35].Action				= HFT_SEL_2MIN_TBL2;				// oport0/1 from GMIN-R

	*hftSelects = sel;

	return VSTATUS_OK;
}

static boolean
_fill_stl_switch_telemetry_exchange(Topology_t *topop, Node_t *nodep, uint8_t portIndex, STL_SWITCH_TELEM_EXG_CONFIG *tec, STL_SWITCH_TELEM_EXG_TX_PORT_BLK *teb, STL_PORTMASK *portmask, boolean *allPorts,
	STL_PORT_INFO_EXTENSION *pie)
{
	return sm_routing_func_fill_stl_switch_telemetry_exchange(topop, nodep, portIndex, tec, teb, portmask, allPorts, pie);
}

static int
_num_routing_scs(int sls, boolean mc_sl)
{
	if (mc_sl) return 1;

	return 4;
}

static Status_t
_select_scsc_map(Topology_t *topop, Node_t *switchp, int secondary, int *numBlocks, STL_SCSC_MULTISET** scscmap)
{
	DfTopology_t	*dfTop = (DfTopology_t *)topop->routingModule->data;
	Status_t		status = VSTATUS_OK;
	int				i, e, sl, sc, lastSC;
	int				firstSC=-1, secondSC=-1,thirdSC=-1;
	Port_t 			*ingressPortp = NULL;
	STL_SCSC_MULTISET *scsc=NULL;
	STL_SCSCMAP		scscPlus1;
	STL_SCSCMAP		scscPlus2;
	STL_SCSCMAP		scscNoChg;
	STL_SCSCMAP		*ingressMap;
	int				block=0;
	int				needsSet=0;
	int				sendToPorts = 0;
	bitset_t		linkSLsInuse;

	*numBlocks = 0;

	if (topology_passcount && !topology_switch_port_changes)
		return VSTATUS_OK;

	if (vs_pool_alloc(&sm_pool, sizeof(STL_SCSC_MULTISET)*4, (void *) &scsc) != VSTATUS_OK) {
		return VSTATUS_BAD;
	}

	memset(scsc, 0, sizeof(STL_SCSC_MULTISET)*4);

	if (!bitset_init(&sm_pool, &linkSLsInuse, STL_MAX_SLS)) {
		IB_FATAL_ERROR("_generate_scsc_map: No memory for scsc setup, exiting.");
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
	memset(&scscPlus2, 15, sizeof(scscPlus2));
	memset(&scscNoChg, 15, sizeof(scscNoChg));

	for (sl=0; sl<STL_MAX_SLS; sl++) {
		if (!bitset_test(&linkSLsInuse, sl)) continue;

		firstSC = sm_SLtoSC[sl];
		scscNoChg.SCSCMap[firstSC].SC = firstSC;
		scscPlus1.SCSCMap[firstSC].SC = firstSC;
		scscPlus2.SCSCMap[firstSC].SC = firstSC;
		lastSC = firstSC;
		secondSC = thirdSC = -1;

		for (sc=firstSC+1; sc<STL_MAX_SCS; sc++) {
			if (sm_SCtoSL[sc] != sl) continue;

			scscNoChg.SCSCMap[sc].SC = sc;
			scscPlus1.SCSCMap[sc].SC = sc;
			scscPlus2.SCSCMap[sc].SC = sc;

			scscPlus1.SCSCMap[lastSC].SC = sc;
			lastSC = sc;

			if (secondSC < 0)
				secondSC = sc;
			else if (thirdSC < 0) {
				scscPlus2.SCSCMap[firstSC].SC = sc;
				scscPlus2.SCSCMap[secondSC].SC = sc;
				thirdSC = sc;
			}
		}
	}

	// any -> processor, no change
	scsc[block].SCSCMap = scscNoChg;
	for (i=1; i<=switchp->nodeInfo.NumPorts; i++) {
		ingressPortp = sm_get_port(switchp, i);
		if (!sm_valid_port(ingressPortp)) continue;

		needsSet = !ingressPortp->portData->current.scsc ||  sm_config.forceAttributeRewrite;
		if (!needsSet) {
			for (e= bitset_find_first_one(&dfTop->ProcessorLinks); e>0;
				 e= bitset_find_next_one(&dfTop->ProcessorLinks, e+1)) {
				if (e==0) continue;
				ingressMap = sm_lookupPortDataSCSCMap(ingressPortp, e-1, secondary);

				if (!ingressMap || memcmp((void *)&scsc[block].SCSCMap, (void *)&ingressMap, sizeof(STL_SCSCMAP)) != 0) {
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
		memcpy(scsc[block].EgressPortMask, dfTop->ProcessorPortmask, STL_PORT_SELECTMASK_SIZE);
		StlClearPortInPortMask(scsc[block].EgressPortMask, 0);
		block++;
	}

	// processor & global -> local, no change
	// secondary : any -> local  0,1->2, 2,3-> no change
	if (!secondary) scsc[block].SCSCMap = scscNoChg;
	else scsc[block].SCSCMap = scscPlus2;

	for (i=1; i<=switchp->nodeInfo.NumPorts; i++) {
		if (!secondary && bitset_test(&dfTop->LocalLinks, i)) continue;

		ingressPortp = sm_get_port(switchp, i);
		if (!sm_valid_port(ingressPortp)) continue;

		needsSet = !ingressPortp->portData->current.scsc ||  sm_config.forceAttributeRewrite;
		if (!needsSet) {
			for (e= bitset_find_first_one(&dfTop->LocalLinks); e>0;
				 e= bitset_find_next_one(&dfTop->LocalLinks, e+1)) {
				ingressMap = sm_lookupPortDataSCSCMap(ingressPortp, e-1, secondary);

				if (!ingressMap || memcmp((void *)&scsc[block].SCSCMap, (void *)&ingressMap, sizeof(STL_SCSCMAP)) != 0) {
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
		memcpy(scsc[block].EgressPortMask, dfTop->LocalXPortmask, STL_PORT_SELECTMASK_SIZE);
		block++;
	}

	// any -> global, +1
	// secondary: any -> global, +2
	if (!secondary) scsc[block].SCSCMap = scscPlus1;
	else scsc[block].SCSCMap = scscPlus2;

	for (i=1; i<=switchp->nodeInfo.NumPorts; i++) {
		ingressPortp = sm_get_port(switchp, i);
		if (!sm_valid_port(ingressPortp)) continue;

		needsSet = !ingressPortp->portData->current.scsc ||  sm_config.forceAttributeRewrite;
		if (!needsSet) {
			for (e= bitset_find_first_one(&dfTop->GlobalLinks); e>0;
				 e= bitset_find_next_one(&dfTop->GlobalLinks, e+1)) {
				ingressMap = sm_lookupPortDataSCSCMap(ingressPortp, e-1, secondary);
				if (!ingressMap || memcmp((void *)&scsc[block].SCSCMap, (void *)&ingressMap, sizeof(STL_SCSCMAP)) != 0) {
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
		memcpy(scsc[block].EgressPortMask, dfTop->GlobalPortmask, STL_PORT_SELECTMASK_SIZE);
		block++;
	}

	// local -> local, 0,1->2, 2,3-> no change
	sendToPorts = 0;
	scsc[block].SCSCMap = scscPlus2;

	for (i= bitset_find_first_one(&dfTop->LocalLinks); i>0;
		 i= bitset_find_next_one(&dfTop->LocalLinks, i+1)) {
		if (secondary) break;

		ingressPortp = sm_get_port(switchp, i);
		if (!sm_valid_port(ingressPortp)) continue;

		needsSet = !ingressPortp->portData->current.scsc ||  sm_config.forceAttributeRewrite;
		if (!needsSet) {
			for (e= bitset_find_first_one(&dfTop->LocalLinks); e>0;
				 e= bitset_find_next_one(&dfTop->LocalLinks, e+1)) {
				ingressMap = sm_lookupPortDataSCSCMap(ingressPortp, e-1, secondary);

				if (!ingressMap || memcmp((void *)&scsc[block].SCSCMap, (void *)&ingressMap, sizeof(STL_SCSCMAP)) != 0) {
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
		memcpy(scsc[block].EgressPortMask, dfTop->LocalXPortmask, STL_PORT_SELECTMASK_SIZE);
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

static boolean
_handle_fabric_change(Topology_t *topop, Node_t *oldSwitchp, Node_t *switchp)
{
	IB_LOG_WARN_FMT(__func__, "%s", sm_nodeDescString(switchp));
	//init_override_hft(topop, switchp);
	return 1;
}

static Status_t
_setup_xft(Topology_t *topop, Node_t *switchp, Node_t *nodep, Port_t *orig_portp, uint8_t *portnos) {
	return VSTATUS_OK;
}

/////////////////////////////////////////////////////////////////////////////////////////////////////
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
	int i;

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

	get_oportSelect(&hft->Hft.Control->OportSelectMask);
	hft->Hft.Control->SelectTop = DF_SELECT_NUM;
	hft->Hft.Control->s.IsOverrideEnabled = topop->routingModule->funcs.override_in_use();

	// VLs 0-3, 4-7
	for (i=0; i<4;i++) {
		hft->Hft.Control->VLLevel[i] = i;
		hft->Hft.Control->VLLevel[i+4] = i;
	}
	hft->Hft.Control->VLLevel[15] = 0;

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

static Status_t
init_override_hft(Topology_t * topop, Node_t* switchp)
{
	STL_HFT_DATA	*hft;
	Status_t s = VSTATUS_OK;

	if (!topop->routingModule->funcs.override_in_use())
		return VSTATUS_OK;

	s = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *) &hft);
	if (s!= VSTATUS_OK) return s;

	memset(hft, 0, sizeof(STL_HFT_DATA));

	if (switchp->switchInfo.CapabilityMask.s.IsBcamOverrideSupported) {
		hft->TableType = STL_HFT_BCAM_OVERRIDE_DATA;

		// Applies to all ports
		StlSetAllPortsInPortMask(hft->Ports, switchp->nodeInfo.NumPorts);

		s = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_BCAM_OVERRIDE)*switchp->switchInfo.HierarchicalOverrideCap, &hft->Hft.HftPtr);
		if (s!= VSTATUS_OK) {
			vs_pool_free(&sm_pool, (void *)hft);
			return s;
		}

		switchp->dirty.HftOverrides = hft;

		memset(hft->Hft.HftPtr, 0, sizeof(STL_HFT_BCAM_OVERRIDE)*switchp->switchInfo.HierarchicalOverrideCap);
	} else {
		hft->TableType = STL_HFT_OVERRIDE_DATA;

		// Applies to all ports
		StlSetAllPortsInPortMask(hft->Ports, switchp->nodeInfo.NumPorts);

		s = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_OVERRIDE)*switchp->switchInfo.HierarchicalOverrideCap, &hft->Hft.HftPtr);
		if (s!= VSTATUS_OK) {
			vs_pool_free(&sm_pool, (void *)hft);
			return s;
		}

		switchp->dirty.HftOverrides = hft;

		memset(hft->Hft.HftPtr, 0, sizeof(STL_HFT_OVERRIDE)*switchp->switchInfo.HierarchicalOverrideCap);
	}

	return VSTATUS_OK;
}

static void
ShufflePorts(int *ports, size_t n)
{
	if(n>2) {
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
getNumRows(int maxRows, int val)
{
	int i, numRows = val/OPORTS_PER_FDB_ENTRY;
	if (val%OPORTS_PER_FDB_ENTRY)
		numRows++;

	if (numRows > maxRows)
		return maxRows;

	// must be a power of 2
	i=0;
	while (numRows > (1<<i)) {
		i++;
	}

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

static Status_t
_discover_node_port(Topology_t *topop, Node_t *nodep, Port_t *portp, void *context)
{
	Node_t			*neighbor;
	DfTopology_t	*dfTop = (DfTopology_t *)topop->routingModule->data;

	if (nodep->nodeInfo.NodeType != NI_TYPE_SWITCH)
		return VSTATUS_OK;

	// If this is the first time the RM has seen this switch, setup the routing data
	// and queue it.  If LID assignment strategy is hierarchical, the RM has already
	// processed this switch during LID assignment.
	if (!nodep->routingData &&
		queueSwitch(topop, nodep) != VSTATUS_OK) {
		return VSTATUS_BAD;
	}

	neighbor = sm_find_node(topop, portp->nodeno);
	if (neighbor) {
		if (neighbor->nodeInfo.NodeType != NI_TYPE_SWITCH) {
			if (bitset_test(&dfTop->LocalLinks, portp->index)) {
				IB_LOG_ERROR_FMT(__func__, "Switch %s processor link %d"FMT_PN" is also a local link", sm_nodeDescString(nodep), portp->index, sm_GetLogPortName(portp));
				return VSTATUS_BAD;
			}
			if (bitset_test(&dfTop->GlobalLinks, portp->index)) {
				IB_LOG_ERROR_FMT(__func__, "Switch %s processor link %d"FMT_PN" is also a global link", sm_nodeDescString(nodep), portp->index, sm_GetLogPortName(portp));
				return VSTATUS_BAD;
			}
			bitset_set(&dfTop->ProcessorLinks, portp->index);

		} else {
			// Check if RM is seeing this switch for the first time, if so setup
			// the routing data and queue it.
			if (!neighbor->routingData && queueSwitch(topop, neighbor) != VSTATUS_OK)
				return VSTATUS_BAD;

			if (((DfNode_t*)neighbor->routingData)->Group == ((DfNode_t*)nodep->routingData)->Group) {
				if (bitset_test(&dfTop->ProcessorLinks, portp->index)) {
					IB_LOG_ERROR_FMT(__func__, "Switch %s local link %d"FMT_PN" is also a processor link", sm_nodeDescString(nodep), portp->index, sm_GetLogPortName(portp));
					return VSTATUS_BAD;
				}
				if (bitset_test(&dfTop->GlobalLinks, portp->index)) {
					IB_LOG_ERROR_FMT(__func__, "Switch %s local link %d"FMT_PN" is also a global link", sm_nodeDescString(nodep), portp->index, sm_GetLogPortName(portp));
					return VSTATUS_BAD;
				}
				bitset_set(&dfTop->LocalLinks, portp->index);

			} else if (((DfNode_t*)neighbor->routingData)->Group > 0) {
				if (bitset_test(&dfTop->ProcessorLinks, portp->index)) {
					IB_LOG_ERROR_FMT(__func__, "Switch %s global link %d"FMT_PN" is also a processor link", sm_nodeDescString(nodep), portp->index, sm_GetLogPortName(portp));
					return VSTATUS_BAD;
				}
				if (bitset_test(&dfTop->LocalLinks, portp->index)) {
					IB_LOG_ERROR_FMT(__func__, "Switch %s global link %d"FMT_PN" is also a local link", sm_nodeDescString(nodep), portp->index, sm_GetLogPortName(portp));
					return VSTATUS_BAD;
				}
				bitset_set(&dfTop->GlobalLinks, portp->index);
			}
		}
	}
	return VSTATUS_OK;
}

static Status_t
_post_process_discovery(Topology_t *topop, Status_t discoveryStatus, void *context)
{
	Status_t		status = VSTATUS_OK;
	DfTopology_t	*dfTop = (DfTopology_t *)topop->routingModule->data;
	int				group, p;
	Node_t			*switchp, *nextNodep;
	Port_t			*portp;
	uint64_t		sTime, eTime;

	if (smDebugPerf) {
		vs_time_get(&sTime);
	}

	bitset_set(&dfTop->ProcessorLinks, 0);
	for (p=bitset_find_first_one(&dfTop->ProcessorLinks); p>=0;
		 p=bitset_find_next_one(&dfTop->ProcessorLinks, p+1)) {
		StlAddPortToPortMask(dfTop->ProcessorPortmask, p);
	}

	for (p=bitset_find_first_one(&dfTop->LocalLinks); p>=0;
		 p=bitset_find_next_one(&dfTop->LocalLinks, p+1)) {
		StlAddPortToPortMask(dfTop->LocalXPortmask, p);
	}

	for (p=bitset_find_first_one(&dfTop->GlobalLinks); p>=0;
		 p=bitset_find_next_one(&dfTop->GlobalLinks, p+1)) {
		StlAddPortToPortMask(dfTop->GlobalPortmask, p);
	}

	bitset_info_log(&dfTop->ProcessorLinks, "DF Endpoint Links");
	bitset_info_log(&dfTop->LocalLinks, "DF Local Links");
	bitset_info_log(&dfTop->GlobalLinks, "DF Global Links");

	// allocate group closure
	int s = (sizeof(uint32_t) * (sm_config.dfRouting.groups+1) * (sm_config.dfRouting.groups+1) / 32) + 1;
	status = vs_pool_alloc(&sm_pool, s, (void *)&dfTop->dfGroupClosure);
	if (status != VSTATUS_OK) {
		IB_LOG_ERRORRC("Failed to allocate memory for DF closure array; rc:", status);
		return status;
	}
	memset((void *)dfTop->dfGroupClosure, 0, s);

	if (!bitset_init(&sm_pool, &dfTop->GroupsMissingGlobal, sm_config.dfRouting.groups+1)) {
		IB_FATAL_ERROR("_post_process_discovery: No memory for DF setup, exiting.");
	}

	// setup group closure
	for (group = 1; group <= sm_config.dfRouting.groups; group++) {
		for_all_group_switches(dfTop, switchp, group) {
			for (p= bitset_find_first_one(&dfTop->GlobalLinks); p>0;
				 p= bitset_find_next_one(&dfTop->GlobalLinks, p+1)) {
				portp = sm_get_port(switchp, p);
				if (!sm_valid_port(portp) || portp->state <= IB_PORT_DOWN) continue;

				nextNodep = sm_find_node(topop, portp->nodeno);
				if (nextNodep == NULL) continue;
				if (nextNodep->nodeInfo.NodeType != NI_TYPE_SWITCH) continue;

				GroupClosureSet(group, ((DfNode_t*)nextNodep->routingData)->Group);
			}
		}

		int group2;
		for (group2 = 1; group2 <= sm_config.dfRouting.groups; group2++) {
			if (group == group2) continue;
			if (!GroupClosureTest(group, group2)) {
				bitset_set(&dfTop->GroupsMissingGlobal, group);
				if (!sm_config.dfRouting.debug) break;
				IB_LOG_WARN_FMT(__func__, "Dragonfly group %d no connection to group %d",
					group, group2);
			}
		}
	}

	if (bitset_nset(&dfTop->GroupsMissingGlobal)) {
		bitset_info_log(&dfTop->GroupsMissingGlobal, "Groups Missing Global links:");
	}

	if (smDebugPerf) {
		vs_time_get(&eTime);
		IB_LOG_INFINI_INFO("END post_process_discovery; elapsed time(usecs)=", (int)(eTime-sTime));
	}

	return VSTATUS_OK;
}

static void
dump_link_personalities(Topology_t *topop, Node_t *switchp, bitset_t *links, const char *title) 
{
	int p;
	Node_t *nextNodep;
	Port_t *swportp, *nextPortp;

	IB_LOG_INFINI_INFO_FMT(__func__, "Dump DF Personalities - %s:", title);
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

			if (nextNodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {
				IB_LOG_INFINI_INFO_FMT(__func__, "SW:%s,%s,%d"FMT_PN",%s <-> SW:%s,%s,%d"FMT_PN",%s",
					sm_nodeDescString(switchp), StlChipPersonalityToText(switchp->personality),
					p, sm_GetLogPortName(swportp), StlPortPersonalityToText(swportp->portData->personality),
					sm_nodeDescString(nextNodep), StlChipPersonalityToText(nextNodep->personality),
					nextPortp->index, sm_GetLogPortName(nextPortp), StlPortPersonalityToText(nextPortp->portData->personality));
			} else {
				IB_LOG_INFINI_INFO_FMT(__func__, "SW:%s,%s,%d"FMT_PN",%s <-> HFI:%s,%d"FMT_PN,
					sm_nodeDescString(switchp), StlChipPersonalityToText(switchp->personality),
					p, sm_GetLogPortName(swportp), StlPortPersonalityToText(swportp->portData->personality),
					sm_nodeDescString(nextNodep), nextPortp->index, sm_GetLogPortName(nextPortp));
			}
		}
	}
	IB_LOG_INFINI_INFO_FMT(__func__, "Dump DF Personalities - Completed");
}

static void
dump_switches_personalities(Topology_t * topop)
{
	DfTopology_t *dfTop = (DfTopology_t *)topop->routingModule->data;
	int group;
	Node_t *switchp;

	// Process groups
	for (group = 1; group <= sm_config.dfRouting.groups; group++) {
		// Process switches in the group
		for_all_group_switches(dfTop, switchp, group) {
			// Process Processor links
			(void)dump_link_personalities(topop, switchp, &dfTop->ProcessorLinks, "Processor Links"); 

			// Process Local links
			(void)dump_link_personalities(topop, switchp, &dfTop->LocalLinks, "Local Links"); 

			// Process Global links
			(void)dump_link_personalities(topop, switchp, &dfTop->GlobalLinks, "Global Links"); 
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
			case PP_DRAGONFLY_HFI_PORT:
				if (nextNodep->nodeInfo.NodeType == NI_TYPE_CA) {
					// Only assign personality to the switch port. HFIs do not
					// have chip and port personalities.
					sm_set_sw_port_personality(swportp, personality);
					if (sm_config.dfRouting.debug > 1) {
						IB_LOG_INFINI_INFO_FMT(__func__, "SW:%s,%s,%d"FMT_PN",%s <-> HFI:%s,%s,%d"FMT_PN",%s",
							sm_nodeDescString(switchp), StlChipPersonalityToText(switchp->personality),
							swportp->index, sm_GetLogPortName(swportp), StlPortPersonalityToText(personality),
							sm_nodeDescString(nextNodep), StlChipPersonalityToText(nextNodep->personality),
							nextPortp->index, sm_GetLogPortName(nextPortp), StlPortPersonalityToText(nextPortp->portData->personality));
					}
				}
				break;

			case PP_DRAGONFLY_LOCAL_PORT:
			case PP_DRAGONFLY_GLOBAL_PORT:
				if (nextNodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {
					sm_set_sw_port_personality(swportp, personality);
					sm_set_sw_port_personality(nextPortp, personality);
					if (sm_config.dfRouting.debug > 1) {
						IB_LOG_INFINI_INFO_FMT(__func__, "SW:%s,%s,%d"FMT_PN",%s <-> SW:%s,%s,%d"FMT_PN",%s",
							sm_nodeDescString(switchp), StlChipPersonalityToText(switchp->personality),
							swportp->index, sm_GetLogPortName(swportp), StlPortPersonalityToText(personality),
							sm_nodeDescString(nextNodep), StlChipPersonalityToText(nextNodep->personality),
							nextPortp->index, sm_GetLogPortName(nextPortp), StlPortPersonalityToText(nextPortp->portData->personality));
					}
				}
				break;

			default:
				sm_set_sw_port_personality(swportp, PP_MAX);
				sm_set_sw_port_personality(nextPortp, PP_MAX);
				IB_LOG_WARN_FMT(__func__, "Invalid Dragonfly port personality for switch %s,%s,%d"FMT_PN": %d,%s",
					sm_nodeDescString(switchp), StlChipPersonalityToText(switchp->personality), swportp->index,
					sm_GetLogPortName(swportp), personality, StlPortPersonalityToText(personality));
				break;
			}
		}
	}
}

static Status_t
_init_switches_personalities(Topology_t * topop)
{
	DfTopology_t *dfTop = (DfTopology_t *)topop->routingModule->data;
	int group;
	Node_t *switchp;

	// Process groups
	for (group = 1; group <= sm_config.dfRouting.groups; group++) {
		// Process switches in the group
		for_all_group_switches(dfTop, switchp, group) {
			sm_set_sw_chip_personality(switchp, CP_DRAGONFLY_SWITCH);

			// Process Processor links
			(void)setPortPersonality(topop, switchp, &dfTop->ProcessorLinks, PP_DRAGONFLY_HFI_PORT);

			// Process Local links
			(void)setPortPersonality(topop, switchp, &dfTop->LocalLinks, PP_DRAGONFLY_LOCAL_PORT);

			// Process Global links
			(void)setPortPersonality(topop, switchp, &dfTop->GlobalLinks, PP_DRAGONFLY_GLOBAL_PORT); 
		}
	}

	if (sm_config.dfRouting.debug) {
		(void)dump_switches_personalities(topop);
	}

	return VSTATUS_OK;
}

static int
selectLocalMin(Topology_t *topop, Node_t *switchp, Node_t *toSwitchp, int *oports)
{
	DfTopology_t	*dfTop = (DfTopology_t *)topop->routingModule->data;
	int				i, j, k, p, numPorts = 0;
	Node_t			*nextSwitchp;
	Port_t			*portp;
	uint16_t		bestCost = 0xffff;

	i = switchp->swIdx;
	j = toSwitchp->swIdx;
	if (i==j)
		return 0;

	bestCost = topop->cost[Index(i,j)];

	for (p= bitset_find_first_one(&dfTop->LocalLinks); p>0;
		 p= bitset_find_next_one(&dfTop->LocalLinks, p+1)) {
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
	return numPorts;
}

static int
selectGlobalMin(Topology_t *topop, Node_t *switchp, int destGroup, int *oports)
{
	DfTopology_t	*dfTop = (DfTopology_t *)topop->routingModule->data;
	DfNode_t		*dfSwp = (DfNode_t *)switchp->routingData;
	DfNode_t		*nextDfSwp;
	int				p, numPorts = 0;
	Node_t			*nextSwitchp, *groupSwitchp;
	Port_t			*portp;
	uint16_t		curCost, bestCost = 0xffff;
	int 		 	localGroupClosure = GroupClosureTest(dfSwp->Group, destGroup);

	for (p= bitset_find_first_one(&dfTop->GlobalLinks); p>0;
		 p= bitset_find_next_one(&dfTop->GlobalLinks, p+1)) {
		portp = sm_get_port(switchp, p);

		if (!sm_valid_port(portp) || portp->state <= IB_PORT_DOWN)
			continue;

		nextSwitchp = sm_find_node(topop, portp->nodeno);
		if (nextSwitchp == NULL) continue;

		nextDfSwp = (DfNode_t *)nextSwitchp->routingData;
		if ((nextDfSwp->Group == destGroup) ||
			(!localGroupClosure && GroupClosureTest(nextDfSwp->Group, destGroup))) {
			oports[numPorts]= p;
			numPorts++;
		}
	}

	if (!numPorts) {
		for_all_group_switches(dfTop, groupSwitchp, dfSwp->Group) {
			if (switchp == groupSwitchp) continue;
			for (p= bitset_find_first_one(&dfTop->GlobalLinks); p>0;
				 p= bitset_find_next_one(&dfTop->GlobalLinks, p+1)) {

				portp = sm_get_port(groupSwitchp, p);
				if (!sm_valid_port(portp)) continue;

				nextSwitchp = sm_find_node(topop, portp->nodeno);
				if (nextSwitchp == NULL) continue;
				nextDfSwp = (DfNode_t *)nextSwitchp->routingData;

				if ((nextDfSwp->Group == destGroup) ||
					(!localGroupClosure && GroupClosureTest(nextDfSwp->Group, destGroup))) {
					// connected or next group is connected

					curCost =  topop->cost[Index(switchp->swIdx,groupSwitchp->swIdx)];
					if (numPorts == 0) {
						numPorts = selectLocalMin(topop, switchp, groupSwitchp, oports);
						bestCost = curCost;

					} else if (curCost < bestCost) {
						numPorts = selectLocalMin(topop, switchp, groupSwitchp, oports);
						bestCost = curCost;

					} else if (curCost == bestCost) {
						numPorts += selectLocalMin(topop, switchp, groupSwitchp, &oports[numPorts]);
					}
					break;
				}
			}
		}
	}

	return numPorts;
}

static int
selectGlobalMinFull(Topology_t *topop, Node_t *switchp, int destGroup, int *oports)
{
	DfTopology_t	*dfTop = (DfTopology_t *)topop->routingModule->data;
	DfNode_t		*dfSwp = (DfNode_t *)switchp->routingData;
	int				p, numPorts = 0;
	Node_t			*nextSwitchp, *groupSwitchp;
	Port_t			*portp;

	if (!GroupClosureTest(dfSwp->Group, destGroup)) {
		// fall back to shortest path
		return selectGlobalMin(topop, switchp, destGroup, oports);
	}

	for_all_group_switches(dfTop, groupSwitchp, dfSwp->Group) {
		for (p= bitset_find_first_one(&dfTop->GlobalLinks); p>0;
			 p= bitset_find_next_one(&dfTop->GlobalLinks, p+1)) {
			portp = sm_get_port(groupSwitchp, p);
			if (!sm_valid_port(portp) || portp->state <= IB_PORT_DOWN) continue;

			nextSwitchp = sm_find_node(topop, portp->nodeno);
			if (nextSwitchp == NULL) continue;
			if (((DfNode_t*)nextSwitchp->routingData)->Group != destGroup) continue;

			if (switchp == groupSwitchp) {
				oports[numPorts] = p;
				numPorts++;
			} else {
				// can yield multiple entries with same port
				numPorts += selectLocalMin(topop, switchp, groupSwitchp, &oports[numPorts]);
			}
		}
	}

	if (numPorts) {
		return numPorts;
	}

	// fall back to shortest path
	return selectGlobalMin(topop, switchp, destGroup, oports);
}

static int
selectGlobalNmin(Topology_t * topop, Node_t *switchp, int isProcessor, int *portGroup)
{
	DfTopology_t *dfTop = (DfTopology_t *)topop->routingModule->data;
	Node_t	*nextSwitchp;
	Port_t	*portp, *rportp;
	int		p, rp;
	int		numPorts = 0;

	if (!dfTop) return 0;

	int missingLinks = (bitset_nset(&dfTop->GroupsMissingGlobal));

	for (p= bitset_find_first_one(&dfTop->GlobalLinks); p>0;
		 p= bitset_find_next_one(&dfTop->GlobalLinks, p+1)) {
		portp = sm_get_port(switchp, p);
		if (!sm_valid_port(portp)) continue;

		portGroup[numPorts] = p;
		numPorts++;
	}

	if (isProcessor) {
		for (p= bitset_find_first_one(&dfTop->LocalLinks); p>0;
			 p= bitset_find_next_one(&dfTop->LocalLinks, p+1)) {

			portp = sm_get_port(switchp, p);
			if (!sm_valid_port(portp)) continue;

			nextSwitchp = sm_find_node(topop, portp->nodeno);
			if (!nextSwitchp ||
				nextSwitchp->nodeInfo.NodeType != NI_TYPE_SWITCH)
				continue;

			for (rp= bitset_find_first_one(&dfTop->GlobalLinks); rp>0;
				 rp= bitset_find_next_one(&dfTop->GlobalLinks, rp+1)) {
				rportp = sm_get_port(nextSwitchp, rp);
				if (!sm_valid_port(rportp) || rportp->state <= IB_PORT_DOWN)
					continue;

				portGroup[numPorts] = p;
				numPorts++;
			}
		}
	}

	if (missingLinks) {
		int group;
		for (group = bitset_find_first_one(&dfTop->GroupsMissingGlobal); group >= 0;
			 group = bitset_find_next_one(&dfTop->GroupsMissingGlobal, group+1)) {

		}
	}

	return numPorts;
}

//
// GENERATE LOCAL_MIN
//
// Compute selects based on number of switches and nodes per group
// Up to 4 rows per switch is assumed
//
static Status_t
generateLocalMin(Topology_t * topop, int group, Node_t *switchp)
{
	DfTopology_t	*dfTop = (DfTopology_t *)topop->routingModule->data;
	DfNode_t		*dfSwp = (DfNode_t *)switchp->routingData;
	int				printFirst = sm_config.dfRouting.debug;
	Status_t		status = VSTATUS_OK;
	Node_t			*toSwitchp;
	Port_t			*swportp;
	STL_HFT_DATA	*hft;
	STL_HFT_DATA	*hftcontrol=NULL;
	Select32_t		tsel1, tsel2, osel1;
	int				destProcessor;
	int				p, totalBlocks;
	uint16_t		address, oportEntry;
	int				smlidGroup, smlidSwitch;
	int				portGroup[256];
	int				portCount=0;

	smlidGroup  = (sm_lid & dfTop->GroupMask) >> dfTop->GroupShift;
	smlidSwitch = (sm_lid & dfTop->SwitchMask) >> dfTop->SwitchShift;

	if (sm_config.dfRouting.nodesPerSwitch > 32) {
		IB_LOG_WARN_FMT(__func__, "Dragonfly has too many nodes per switch %d", sm_config.dfRouting.nodesPerSwitch);
		return VSTATUS_BAD;
	}

	// determine minimal number of rows for switch processor ports and cport.
	int numRows = getNumRows(switchp->switchInfo.HierarchicalFDBCap/OPORTS_PER_FDB_ENTRY,
								sm_config.dfRouting.nodesPerSwitch+1);

	// sel1 = (sw Mask) >> (node bits - (numRows-1))
	memset(&tsel1, 0, sizeof(tsel1));
	tsel1.Mask = dfTop->SwitchMask;
	tsel1.Shift = dfTop->SwitchShift - (getShift(numRows));

	// Row among 4 rows:
	// tsel2 = node >> 3
	memset(&tsel2, 0, sizeof(tsel2));
	tsel2.Mask = dfTop->HFIMask;
	tsel2.Shift = 3;

	// entry in row = node & 7
	memset(&osel1, 0, sizeof(osel1));
	osel1.Mask = dfTop->HFIMask & 7;

	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *)&hft);
	if (status != VSTATUS_OK) return status;
	memset(hft, 0, sizeof(STL_HFT_DATA));

	hft->TableNum = local_min;
	hft->TableType = STL_HFT_TABLE_CONTROL_DATA;
	hftcontrol = hft;

	StlCombinePortMasks(hft->Ports, dfTop->ProcessorPortmask);
	StlCombinePortMasks(hft->Ports, dfTop->LocalXPortmask);
	StlCombinePortMasks(hft->Ports, dfTop->GlobalPortmask);

	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_TBL_CONTROL), &hft->Hft.HftPtr);
	if (status != VSTATUS_OK) {
		vs_pool_free(&sm_pool, (void *)hft);
		return status;
	}

	hft->next = switchp->hft[STL_HFT_TABLE_CONTROL_DATA];
	switchp->hft[STL_HFT_TABLE_CONTROL_DATA] = hft;

	memset(hft->Hft.HftPtr, 0, sizeof(STL_HFT_TBL_CONTROL));

	hft->Hft.TableControl->FDBTop = sm_config.dfRouting.switchesPerGroup*numRows-1;
	hft->Hft.TableControl->FDBEntrySize = FDB_ENTRY_NONE;

	hft->Hft.TableControl->TableSelect.DSelect1 = tsel1;
	hft->Hft.TableControl->TableSelect.DSelect2 = tsel2;
	hft->Hft.TableControl->TableSelectAdaptive = hft->Hft.TableControl->TableSelect;

	hft->Hft.TableControl->OportSelect.DSelect1 = osel1;
	hft->Hft.TableControl->OportSelectAdaptive = hft->Hft.TableControl->OportSelect;

	hft->Hft.TableControl->AtTargetMask = dfTop->GroupMask;
	hft->Hft.TableControl->AtTargetCompare = group<<dfTop->GroupShift;

	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *)&hft);
	if (status != VSTATUS_OK) return status;

	memset(hft, 0, sizeof(STL_HFT_DATA));

	hft->TableNum = local_min;
	hft->EntrySize = FDB_ENTRY_NONE;
	hft->TableType = STL_HFT_ROUTE_DATA;
	StlCombinePortMasks(hft->Ports, dfTop->ProcessorPortmask);
	StlCombinePortMasks(hft->Ports, dfTop->LocalXPortmask);
	StlCombinePortMasks(hft->Ports, dfTop->GlobalPortmask);

	hft->TableSize = sm_config.dfRouting.switchesPerGroup*numRows*OPORTS_PER_FDB_ENTRY;
	totalBlocks = STL_HFT_BLOCKS(hft->TableSize, OPORTS_PER_BLOCK);

	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_BLK) * totalBlocks, &hft->Hft.HftPtr);
	if (status != VSTATUS_OK) {
		vs_pool_free(&sm_pool, (void *)hft);
		return status;
	}

	hft->next = switchp->hft[STL_HFT_ROUTE_DATA];
	switchp->hft[STL_HFT_ROUTE_DATA] = hft;

	memset(hft->Hft.Routes, 0x7f, sizeof(STL_HFT_BLK) * totalBlocks);

	// Setup local lid & smlid min hft setup information
	// Used for setting up minimal routing with LRDR prior
	// to switching to LR routing.
	switchp->localHftTable = local_min;
	switchp->localHftBlock = dfSwp->GroupSwIdx*numRows/8;
	if (sm_config.sm_debug_routing)
		IB_LOG_INFINI_INFO_FMT(__func__,"Switch %s local LID in table localMin(%d) block %d",
				sm_nodeDescString(switchp), switchp->localHftTable, switchp->localHftBlock);

	swportp = sm_get_port(switchp, 0);
	if (sm_valid_port(swportp) &&
		(smlidGroup == (swportp->portData->lid & dfTop->GroupMask) >> dfTop->GroupShift)) {
		switchp->smlidHftTable = local_min;
		switchp->smlidHftBlock = smlidSwitch*numRows/OPORTS_PER_FDB_ENTRY;
		if (sm_config.sm_debug_routing)
			IB_LOG_INFINI_INFO_FMT(__func__,"Switch %s smLID in table localMin(%d) block %d",
					sm_nodeDescString(switchp), switchp->smlidHftTable, switchp->smlidHftBlock);
	}

	for (p= bitset_find_first_one(&dfTop->ProcessorLinks); p>=0;
		 p= bitset_find_next_one(&dfTop->ProcessorLinks, p+1)) {
		// group offset + port within the <numRows> rows
		address = dfSwp->GroupSwIdx*numRows+p/8;

		// local destination, cport & processor ports
		oportEntry = (address%8)*8+p%8;
		hft->Hft.Routes[address/OPORTS_PER_FDB_ENTRY].Oports[oportEntry].s.PortNum = p;
	}

	for_all_group_switches(dfTop, toSwitchp, group) {
		if (switchp == toSwitchp) continue;

		if ((portCount = selectLocalMin(topop, switchp, toSwitchp, portGroup)) == 0)
			continue;

		ShufflePorts(portGroup, portCount);

		int curPort = 0;
		DfNode_t *toDfSwp = (DfNode_t *)toSwitchp->routingData;

		for (destProcessor= bitset_find_first_one(&dfTop->ProcessorLinks); destProcessor>=0;
			 destProcessor= bitset_find_next_one(&dfTop->ProcessorLinks, destProcessor+1)) {
			address = toDfSwp->GroupSwIdx*numRows+destProcessor/8;
			if (address/OPORTS_PER_FDB_ENTRY >= totalBlocks) {
				IB_LOG_WARN_FMT(__func__, "Bad local_min setup %s %s address %d totalBlocks %d swIdx %d numRows %d destProc %d",
					sm_nodeDescString(switchp), sm_nodeDescString(toSwitchp), address, totalBlocks, toDfSwp->GroupSwIdx, numRows, destProcessor);
				return VSTATUS_BAD;
			}
			oportEntry = (address%8)*8+destProcessor%8;
			hft->Hft.Routes[address/OPORTS_PER_FDB_ENTRY].Oports[oportEntry].s.PortNum = portGroup[curPort%portCount];
			curPort++;
		}
	}

	if (printFirst) {
		FILE *local_min_file;
		if ((local_min_file = fopen("/var/log/local_min.txt","w"))) {
			fprintf(local_min_file, "%u,%u,%u: table %d", group, dfSwp->GroupSwIdx, 1, hft->TableNum);
			debug_print_hft(local_min_file, hftcontrol);
			debug_print_hft(local_min_file, hft);
			fclose(local_min_file);
		}
		printFirst = 0;
	}

	return VSTATUS_OK;
}

// GENERATE LOCAL_NON_MIN TABLE
//
// This is needed to allow non-minimal routing when SRC_GRP==DST_GRP
// Local non-min table is the same on both processor and global ports
//
static Status_t
generateLocalNonMin(Topology_t * topop, int group, Node_t *switchp)
{
	DfTopology_t	*dfTop = (DfTopology_t *)topop->routingModule->data;
	DfNode_t		*dfSwp = (DfNode_t *)switchp->routingData;
	static int		printFirst = 1;
	int				printSecond = 0;
	Status_t		status = VSTATUS_OK;
	Port_t			*portp;
	int				address, nextPort, p, i;
	int				portGroup[256];
	int				portCount=0;
	STL_HFT_DATA	*hft;
	STL_HFT_DATA	*hftcontrol=NULL;

	//
	// Setup control table
	//
	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *) &hft);
	if (status != VSTATUS_OK) return status;
	memset(hft, 0, sizeof(STL_HFT_DATA));

	StlCombinePortMasks(hft->Ports, dfTop->ProcessorPortmask);
	StlCombinePortMasks(hft->Ports, dfTop->GlobalPortmask);

	hft->TableType = STL_HFT_TABLE_CONTROL_DATA;
	hft->TableNum = local_non_min;
	hftcontrol = hft;

	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_TBL_CONTROL), &hft->Hft.HftPtr);
	if (status != VSTATUS_OK) {
		vs_pool_free(&sm_pool, (void *)hft);
		return status;
	}

	hft->next = switchp->hft[STL_HFT_TABLE_CONTROL_DATA];
	switchp->hft[STL_HFT_TABLE_CONTROL_DATA] = hft;

	memset(hft->Hft.HftPtr, 0, sizeof(STL_HFT_TBL_CONTROL));

	hft->Hft.TableControl->FDBTop = switchp->switchInfo.HierarchicalFDBCap/NON_MIN_TBL_FACTOR/OPORTS_PER_FDB_ENTRY-1;
	hft->Hft.TableControl->FDBEntrySize = FDB_ENTRY_8;
	hft->Hft.TableControl->TableSelect.DSelect1.Mask = hft->Hft.TableControl->FDBTop;
	hft->Hft.TableControl->TableSelectAdaptive.HashRand.Mask = hft->Hft.TableControl->FDBTop;
	hft->Hft.TableControl->OportSelect.HashRand.Mask = 0x3f;
	hft->Hft.TableControl->OportSelectAdaptive.HashRand.Mask = 0x3f;
	hft->Hft.TableControl->AtTargetMask = dfTop->GroupMask | dfTop->SwitchMask;
	hft->Hft.TableControl->AtTargetCompare = (group<<dfTop->GroupShift) |
												(dfSwp->GroupSwIdx<<dfTop->SwitchShift);
	//
	// Setup route table
	//
	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *) &hft);
	if (status != VSTATUS_OK) return status;
	memset(hft, 0, sizeof(STL_HFT_DATA));

	StlCombinePortMasks(hft->Ports, dfTop->ProcessorPortmask);
	StlCombinePortMasks(hft->Ports, dfTop->GlobalPortmask);
	hft->TableType = STL_HFT_ROUTE_DATA;
	hft->TableNum = local_non_min;
	hft->TableSize = switchp->switchInfo.HierarchicalFDBCap/NON_MIN_TBL_FACTOR;
	hft->EntrySize = FDB_ENTRY_8;

	status = vs_pool_alloc(&sm_pool, hft->TableSize, &hft->Hft.HftPtr);
	if (status != VSTATUS_OK) {
		vs_pool_free(&sm_pool, (void *)hft);
		return status;
	}
	hft->next = switchp->hft[STL_HFT_ROUTE_DATA];
	switchp->hft[STL_HFT_ROUTE_DATA] = hft;

	memset(hft->Hft.HftPtr, 0x7f, hft->TableSize);

	portGroup[0] = -1;	// Add self as an option
	portCount = 1;
	for (p= bitset_find_first_one(&dfTop->LocalLinks); p>0;
		 p= bitset_find_next_one(&dfTop->LocalLinks, p+1)) {
		portp = sm_get_port(switchp, p);
		if (!sm_valid_port(portp) || portp->state <= IB_PORT_DOWN) continue;
		portGroup[portCount] = p;
		portCount++;
	}

	nextPort = 0;
	for (address=0;address<(switchp->switchInfo.HierarchicalFDBCap/NON_MIN_TBL_FACTOR/OPORTS_PER_FDB_ENTRY);address++) {
		for (i=0; i<8; i++) {
			if (nextPort == 0)
				ShufflePorts(portGroup, portCount);

			if (portGroup[nextPort] == -1) {
				hft->Hft.Routes[address/OPORTS_PER_FDB_ENTRY].Oports[(address*OPORTS_PER_FDB_ENTRY+i)%64].s.Xbit = 1;
			} else {
				hft->Hft.Routes[address/OPORTS_PER_FDB_ENTRY].Oports[(address*OPORTS_PER_FDB_ENTRY+i)%64].s.PortNum = portGroup[nextPort];
			}
			nextPort++;
			if (nextPort == portCount)
				nextPort = 0;
		}
	}

	FILE *local_non_min_file;
	if (printFirst && sm_config.dfRouting.debug) {
		if ((local_non_min_file = fopen("/var/log/local_non_min.txt","w"))) {
			fprintf(local_non_min_file, "%u,%u,%u: table %d", group, dfSwp->GroupSwIdx, 1, hft->TableNum);
			debug_print_hft(local_non_min_file, hftcontrol);
			debug_print_hft(local_non_min_file, hft);
		}
		printFirst=0;
		printSecond = 1;
	}

	//
	// Setup control table for local ports
	//
	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *) &hft);
	if (status != VSTATUS_OK) return status;
	memset(hft, 0, sizeof(STL_HFT_DATA));

	StlCombinePortMasks(hft->Ports, dfTop->LocalXPortmask);

	hft->TableType = STL_HFT_TABLE_CONTROL_DATA;
	hft->TableNum = local_non_min;
	hftcontrol = hft;

	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_TBL_CONTROL), &hft->Hft.HftPtr);
	if (status != VSTATUS_OK) {
		vs_pool_free(&sm_pool, (void *)hft);
		return status;
	}

	hft->next = switchp->hft[STL_HFT_TABLE_CONTROL_DATA];
	switchp->hft[STL_HFT_TABLE_CONTROL_DATA] = hft;

	memset(hft->Hft.HftPtr, 0, sizeof(STL_HFT_TBL_CONTROL));

	hft->Hft.TableControl->FDBTop = 0;
	hft->Hft.TableControl->FDBEntrySize = FDB_ENTRY_8;
	hft->Hft.TableControl->AtTargetMask = dfTop->GroupMask | dfTop->SwitchMask;
	hft->Hft.TableControl->AtTargetCompare = (group<<dfTop->GroupShift) |
												(dfSwp->GroupSwIdx<<dfTop->SwitchShift);
	//
	// Setup route table
	//
	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *) &hft);
	if (status != VSTATUS_OK) return status;
	memset(hft, 0, sizeof(STL_HFT_DATA));

	StlCombinePortMasks(hft->Ports, dfTop->LocalXPortmask);
	hft->TableType = STL_HFT_ROUTE_DATA;
	hft->TableNum = local_non_min;
	hft->TableSize = 8;
	hft->EntrySize = FDB_ENTRY_8;

	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_BLK), &hft->Hft.HftPtr);
	if (status != VSTATUS_OK) {
		vs_pool_free(&sm_pool, (void *)hft);
		return status;
	}
	hft->next = switchp->hft[STL_HFT_ROUTE_DATA];
	switchp->hft[STL_HFT_ROUTE_DATA] = hft;

	memset(hft->Hft.HftPtr, 0x7f, sizeof(STL_HFT_BLK));
	memset(hft->Hft.HftPtr, 0x80, 8);

	if (printSecond) {
		fprintf(local_non_min_file, "%u,%u,%u: table %d", group, dfSwp->GroupSwIdx, 1, hft->TableNum);
		debug_print_hft(local_non_min_file, hftcontrol);
		debug_print_hft(local_non_min_file, hft);
		fclose(local_non_min_file);
	}

	return VSTATUS_OK;
}

// GENERATE GLOBAL_NON_MIN TABLE
//
// This is needed to allow non-minimal routing when SRC_GRP!=DST_GRP
// Local non-min table is the same on both processor and global ports
//
static Status_t
generateGlobalNonMin(Topology_t * topop, int group, Node_t *switchp)
{
	DfTopology_t	*dfTop = (DfTopology_t *)topop->routingModule->data;
	DfNode_t		*dfSwp = (DfNode_t *)switchp->routingData;
	int				printFirst = sm_config.dfRouting.debug;
	Status_t		status = VSTATUS_OK;
	STL_HFT_DATA	*hft;
	STL_HFT_DATA	*hftcontrol=NULL;
	int				address, nextPort, i;
	int				portGroup[sm_config.dfRouting.switchesPerGroup*sm_config.dfRouting.globalLinks];
	int				portCount=0;

	// setup processor port hft table
	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *)&hft);
	if (status != VSTATUS_OK) return status;
	memset(hft, 0, sizeof(STL_HFT_DATA));

	hft->TableNum = global_non_min;
	hft->TableType = STL_HFT_TABLE_CONTROL_DATA;
	hftcontrol = hft;

	// Control consistent across processor & local ports.
	// Routes differ.
	StlCombinePortMasks(hft->Ports, dfTop->ProcessorPortmask);
	StlCombinePortMasks(hft->Ports, dfTop->LocalXPortmask);

	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_TBL_CONTROL), &hft->Hft.HftPtr);
	if (status != VSTATUS_OK) {
		vs_pool_free(&sm_pool, (void *)hft);
		return status;
	}

	hft->next = switchp->hft[STL_HFT_TABLE_CONTROL_DATA];
	switchp->hft[STL_HFT_TABLE_CONTROL_DATA] = hft;

	memset(hft->Hft.HftPtr, 0, sizeof(STL_HFT_TBL_CONTROL));

	hft->Hft.TableControl->FDBTop = switchp->switchInfo.HierarchicalFDBCap/NON_MIN_TBL_FACTOR/OPORTS_PER_FDB_ENTRY-1;
	hft->Hft.TableControl->TableSelect.HashRand.Mask = hft->Hft.TableControl->FDBTop;
	hft->Hft.TableControl->TableSelectAdaptive.HashRand.Mask = hft->Hft.TableControl->FDBTop;
	hft->Hft.TableControl->OportSelect.HashRand.Mask = 0x3f;
	hft->Hft.TableControl->OportSelectAdaptive.HashRand.Mask = 0x3f;
	hft->Hft.TableControl->FDBEntrySize = FDB_ENTRY_8;

	// Setup processor port route tables.
	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *)&hft);
	if (status != VSTATUS_OK) return status;
	memset(hft, 0, sizeof(STL_HFT_DATA));

	hft->TableNum = global_non_min;
	hft->TableType = STL_HFT_ROUTE_DATA;
	hft->TableSize = switchp->switchInfo.HierarchicalFDBCap/NON_MIN_TBL_FACTOR;
	hft->EntrySize = FDB_ENTRY_8;
	StlCombinePortMasks(hft->Ports, dfTop->ProcessorPortmask);

	status = vs_pool_alloc(&sm_pool, hft->TableSize, &hft->Hft.HftPtr);
	if (status != VSTATUS_OK) {
		vs_pool_free(&sm_pool, (void *)hft);
		return status;
	}

	hft->next = switchp->hft[STL_HFT_ROUTE_DATA];
	switchp->hft[STL_HFT_ROUTE_DATA] = hft;

	memset(hft->Hft.HftPtr, 0x7f, hft->TableSize);

	nextPort = 0;
	portCount = selectGlobalNmin(topop, switchp, 1, portGroup);
	if (portCount) {
		for (address=0;address<(switchp->switchInfo.HierarchicalFDBCap/NON_MIN_TBL_FACTOR/OPORTS_PER_FDB_ENTRY);address++) {
			for (i=0; i<8; i++) {
				if (nextPort == 0)
					ShufflePorts(portGroup, portCount);

				if (portGroup[nextPort] == -1) {
					hft->Hft.Routes[address/OPORTS_PER_FDB_ENTRY].Oports[(address*OPORTS_PER_FDB_ENTRY+i)%64].s.Xbit = 1;
				} else {
					hft->Hft.Routes[address/OPORTS_PER_FDB_ENTRY].Oports[(address*OPORTS_PER_FDB_ENTRY+i)%64].s.PortNum = portGroup[nextPort];
				}
				nextPort++;
				if (nextPort == portCount)
					nextPort = 0;
			}
		}
	}

	if (printFirst) {
		FILE *global_non_min_file;
		if ((global_non_min_file = fopen("/var/log/global_non_min.txt","w"))) {
			fprintf(global_non_min_file, "%u,%u,%u: table %d", group, dfSwp->GroupSwIdx, 1, hft->TableNum);
			debug_print_hft(global_non_min_file, hftcontrol);
			debug_print_hft(global_non_min_file, hft);
			fclose(global_non_min_file);
		}
		printFirst=0;
	}

	// Setup localx port route tables.
	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *)&hft);
	if (status != VSTATUS_OK) return status;
	memset(hft, 0, sizeof(STL_HFT_DATA));

	hft->TableNum = global_non_min;
	hft->TableType = STL_HFT_ROUTE_DATA;
	hft->TableSize = switchp->switchInfo.HierarchicalFDBCap/NON_MIN_TBL_FACTOR;

	StlCombinePortMasks(hft->Ports, dfTop->LocalXPortmask);

	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_BLK) * 128, &hft->Hft.HftPtr);
	if (status != VSTATUS_OK) {
		vs_pool_free(&sm_pool, (void *)hft);
		return status;
	}

	hft->next = switchp->hft[STL_HFT_ROUTE_DATA];
	switchp->hft[STL_HFT_ROUTE_DATA] = hft;

	memset(hft->Hft.HftPtr, 0x7f, sizeof(STL_HFT_BLK) * 128);

	nextPort = 0;
	portCount = selectGlobalNmin(topop, switchp, 0, portGroup);
	if (portCount) {
		for (address=0;address<(switchp->switchInfo.HierarchicalFDBCap/NON_MIN_TBL_FACTOR/OPORTS_PER_FDB_ENTRY);address++) {
			for (i=0; i<8; i++) {
				if (nextPort == 0)
					ShufflePorts(portGroup, portCount);

				if (portGroup[nextPort] == -1) {
					hft->Hft.Routes[address/OPORTS_PER_FDB_ENTRY].Oports[(address*OPORTS_PER_FDB_ENTRY+i)%64].s.Xbit = 1;
				} else {
					hft->Hft.Routes[address/OPORTS_PER_FDB_ENTRY].Oports[(address*OPORTS_PER_FDB_ENTRY+i)%64].s.PortNum = portGroup[nextPort];
				}
				nextPort++;
				if (nextPort == portCount)
					nextPort = 0;
			}
		}
	}

	return VSTATUS_OK;
}

//
// GENERATE GLOBAL_MIN TABLE
//
static Status_t
generateGlobalMin(Topology_t * topop, int group, Node_t *switchp)
{
	DfTopology_t	*dfTop = (DfTopology_t *)topop->routingModule->data;
	DfNode_t		*dfSwp = (DfNode_t *)switchp->routingData;
	int				printFirst = sm_config.dfRouting.debug;
	Status_t		status = VSTATUS_OK;
	STL_HFT_DATA	*hft;
	STL_HFT_DATA	*hftcontrol=NULL;
	Select32_t		tsel1;
	int				i, totalBlocks, numPorts;
	uint32_t		destGroup;
	int				portGroup[256];
	Port_t			*swportp;
	int				smlidGroup;

	smlidGroup  = (sm_lid & dfTop->GroupMask) >> dfTop->GroupShift;
	smlidGroup  = (sm_lid & dfTop->GroupMask) >> dfTop->GroupShift;

	// Each group has a single row
	memset(&tsel1, 0, sizeof(tsel1));
	tsel1.Mask = dfTop->GroupMask;
	tsel1.Shift = dfTop->GroupShift;

	// Setup smlid min hft setup information if sm not in same group.
	// For use in LRDR setup.
	swportp = sm_get_port(switchp, 0);
	if (sm_valid_port(swportp) &&
		(smlidGroup != (swportp->portData->lid & dfTop->GroupMask) >> dfTop->GroupShift)) {

		switchp->smlidHftTable = global_min;
		switchp->smlidHftBlock = smlidGroup/OPORTS_PER_FDB_ENTRY;

		if (sm_config.sm_debug_routing)
			IB_LOG_INFINI_INFO_FMT(__func__,"Switch %s smLID in table globalMin(%d) block %d",
					sm_nodeDescString(switchp), switchp->smlidHftTable, switchp->smlidHftBlock);
	}

	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *)&hft);
	if (status != VSTATUS_OK) return status;
	memset(hft, 0, sizeof(STL_HFT_DATA));

	hft->TableNum = global_min;
	hft->TableType = STL_HFT_TABLE_CONTROL_DATA;
	hftcontrol = hft;

	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_TBL_CONTROL), &hft->Hft.HftPtr);
	if (status != VSTATUS_OK) {
		vs_pool_free(&sm_pool, (void *)hft);
		return status;
	}

	hft->next = switchp->hft[STL_HFT_TABLE_CONTROL_DATA];
	switchp->hft[STL_HFT_TABLE_CONTROL_DATA] = hft;

	memset(hft->Hft.HftPtr, 0, sizeof(STL_HFT_TBL_CONTROL));

	StlCombinePortMasks(hft->Ports, dfTop->ProcessorPortmask);
	StlCombinePortMasks(hft->Ports, dfTop->LocalXPortmask);
	StlCombinePortMasks(hft->Ports, dfTop->GlobalPortmask);

	hft->Hft.TableControl->FDBTop = sm_config.dfRouting.groups;
	hft->Hft.TableControl->FDBEntrySize = FDB_ENTRY_NONE;
	hft->Hft.TableControl->TableSelect.DSelect1 = tsel1;
	hft->Hft.TableControl->TableSelectAdaptive.DSelect1 = tsel1;

	hft->Hft.TableControl->OportSelect.HashRand.Mask = 0x3f;
	hft->Hft.TableControl->OportSelectAdaptive.HashRand.Mask = 0x3f;

	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *)&hft);
	if (status != VSTATUS_OK) return status;

	memset(hft, 0, sizeof(STL_HFT_DATA));

	hft->TableNum = global_min;
	hft->TableType = STL_HFT_ROUTE_DATA;
	hft->TableSize = (sm_config.dfRouting.groups+1)*OPORTS_PER_FDB_ENTRY;
	hft->EntrySize = FDB_ENTRY_NONE;

	StlCombinePortMasks(hft->Ports, dfTop->ProcessorPortmask);
	StlCombinePortMasks(hft->Ports, dfTop->LocalXPortmask);
	StlCombinePortMasks(hft->Ports, dfTop->GlobalPortmask);

	totalBlocks = STL_HFT_BLOCKS(hft->TableSize, OPORTS_PER_BLOCK);

	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_BLK) * totalBlocks, &hft->Hft.HftPtr);
	if (status != VSTATUS_OK) {
		vs_pool_free(&sm_pool, (void *)hft);
		return status;
	}

	hft->next = switchp->hft[STL_HFT_ROUTE_DATA];
	switchp->hft[STL_HFT_ROUTE_DATA] = hft;

	memset(hft->Hft.HftPtr, 0x7f, sizeof(STL_HFT_BLK) * totalBlocks);

	for (destGroup=1;destGroup<=sm_config.dfRouting.groups;destGroup++) {
		if (group==destGroup) continue;
		numPorts = selectGlobalMin(topop, switchp, destGroup, portGroup);
		for (i=0;i<8;i++) {
			if (i >= numPorts) break;
			hft->Hft.Routes[destGroup/8].Oports[(destGroup*8+i)%64].s.PortNum = portGroup[i];
		}
	}

	if (printFirst) {
		FILE *global_min_full_file;
		if ((global_min_full_file = fopen("/var/log/global_min_full.txt","w"))) {
			fprintf(global_min_full_file,"%u,%u,%u: table %d",group, dfSwp->GroupSwIdx,1,hft->TableNum);
			debug_print_hft(global_min_full_file, hftcontrol);
			debug_print_hft(global_min_full_file, hft);
			fclose(global_min_full_file);
		}
		printFirst = 0;
	}

	return VSTATUS_OK;
}

//
// GENERATE GLOBAL_MIN_FULL TABLE
//
static Status_t
generateGlobalMinFull(Topology_t * topop, int group, Node_t *switchp)
{
	DfTopology_t	*dfTop = (DfTopology_t *)topop->routingModule->data;
	DfNode_t		*dfSwp = (DfNode_t *)switchp->routingData;
	int				printFirst = sm_config.dfRouting.debug;
	Status_t		status = VSTATUS_OK;
	STL_HFT_DATA	*hft;
	STL_HFT_DATA	*hftcontrol=NULL;
	Select32_t		tsel1;
	int				i, t, totalBlocks, numPorts;
	uint32_t		destGroup;
	int				portGroup[256];
	STL_HFT_DATA	*hftp[2] = {NULL};

	// Compute select masks based on number of switches and nodes per group
	memset(&tsel1, 0, sizeof(tsel1));
	tsel1.Mask = dfTop->GroupMask;
	tsel1.Shift = dfTop->GroupShift;

	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *)&hft);
	if (status != VSTATUS_OK) return status;
	memset(hft, 0, sizeof(STL_HFT_DATA));

	hft->TableNum = global_min_full;
	hft->TableType = STL_HFT_TABLE_CONTROL_DATA;
	hftcontrol = hft;

	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_TBL_CONTROL), &hft->Hft.HftPtr);
	if (status != VSTATUS_OK) {
		vs_pool_free(&sm_pool, (void *)hft);
		return status;
	}
	hft->next = switchp->hft[STL_HFT_TABLE_CONTROL_DATA];
	switchp->hft[STL_HFT_TABLE_CONTROL_DATA] = hft;

	memset(hft->Hft.HftPtr, 0, sizeof(STL_HFT_TBL_CONTROL));

	StlCombinePortMasks(hft->Ports, dfTop->ProcessorPortmask);
	StlCombinePortMasks(hft->Ports, dfTop->LocalXPortmask);
	StlCombinePortMasks(hft->Ports, dfTop->GlobalPortmask);

	hft->Hft.TableControl->FDBTop = sm_config.dfRouting.groups;
	hft->Hft.TableControl->FDBEntrySize = FDB_ENTRY_NONE;
	hft->Hft.TableControl->TableSelect.DSelect1 = tsel1;
	hft->Hft.TableControl->TableSelectAdaptive.DSelect1 = tsel1;

	hft->Hft.TableControl->OportSelect.HashRand.Mask = 0x3f;
	hft->Hft.TableControl->OportSelectAdaptive.HashRand.Mask = 0x3f;

	for (t=processor; t<global; t++) {
		status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *)&hft);
		if (status != VSTATUS_OK) return status;

		memset(hft, 0, sizeof(STL_HFT_DATA));

		hft->TableNum = global_min_full;
		hft->TableType = STL_HFT_ROUTE_DATA;
		hft->TableSize = (sm_config.dfRouting.groups+1)*8;
		hft->EntrySize = FDB_ENTRY_NONE;

		if (t==localx) {
			StlCombinePortMasks(hft->Ports, dfTop->LocalXPortmask);
			hftp[localx] = hft;
		} else {
			StlCombinePortMasks(hft->Ports, dfTop->ProcessorPortmask);
			StlCombinePortMasks(hft->Ports, dfTop->GlobalPortmask);
			hftp[processor] = hft;
		}

		totalBlocks = STL_HFT_BLOCKS(hft->TableSize, OPORTS_PER_BLOCK);

		status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_BLK) * totalBlocks, &hft->Hft.HftPtr);
		if (status != VSTATUS_OK) {
			vs_pool_free(&sm_pool, (void *)hft);
			return status;
		}

		hft->next = switchp->hft[STL_HFT_ROUTE_DATA];
		switchp->hft[STL_HFT_ROUTE_DATA] = hft;

		memset(hft->Hft.HftPtr, 0x7f, sizeof(STL_HFT_BLK) * totalBlocks);
	}

	for (destGroup=1;destGroup<=sm_config.dfRouting.groups;destGroup++) {
		if (group==destGroup) continue;
		// localx
		// TBD filter links back.  Can use Full if we filter loop back.  This requires
		// per port tables for x ports which are expensive.
		numPorts = selectGlobalMin(topop, switchp, destGroup, portGroup);
		for (i=0;i<8;i++) {
			if (i >= numPorts) break;
			hftp[localx]->Hft.Routes[destGroup/8].Oports[(destGroup*8+i)%64].s.PortNum = portGroup[i];
		}

		// processor/global
		numPorts = selectGlobalMinFull(topop, switchp, destGroup, portGroup);
		for (i=0;i<8;i++) {
			if (i >= numPorts) break;
			hftp[processor]->Hft.Routes[destGroup/8].Oports[(destGroup*8+i)%64].s.PortNum = portGroup[i];
		}
	}

	if (printFirst) {
		FILE *global_min_file;
		if ((global_min_file = fopen("/var/log/global_min.txt","w"))) {
			fprintf(global_min_file, "%u,%u,%u: table %d", group, dfSwp->GroupSwIdx, 1, hftp[processor]->TableNum);
			debug_print_hft(global_min_file, hftcontrol);
			debug_print_hft(global_min_file, hftp[processor]);
			fclose(global_min_file);
		}
		printFirst = 0;
	}

	return VSTATUS_OK;
}


static Status_t
_init_switch_hfts(Topology_t * topop, int * routing_needed, int * rebalance)
{
	Status_t		status = VSTATUS_OK;
	Node_t*			switchp;
	int				group;
	uint64_t		sTime, eTime;
	DfTopology_t	*dfTop = (DfTopology_t *)topop->routingModule->data;

	if (!(topology_cost_path_changes || *rebalance)) {
		return VSTATUS_OK;
	}

	if (topop != sm_topop)
		return VSTATUS_BAD;

	if (smDebugPerf) {
		vs_time_get(&sTime);
		IB_LOG_INFINI_INFO0("entry");
	}

	for (group = 1; group <= sm_config.dfRouting.groups; group++) {
		for_all_group_switches(dfTop, switchp, group) {
			//
			// Generate general control tables if not already setup
			//
			if (!topology_passcount || !bitset_test(&old_switchesInUse, switchp->swIdx)) {
				init_control_hft(topop, switchp);
				init_hft_selects(topop, switchp);
				init_override_hft(topop, switchp);
			}

			//
			// Generate routing tables
			//
			if ((status = generateLocalMin(topop, group, switchp)) != VSTATUS_OK) {
				return status;
			}

			if ((status = generateLocalNonMin(topop, group, switchp)) != VSTATUS_OK) {
				return status;
			}

			// TBD - add Global NMin overrides for groups not accessible for next hop group
			if ((status = generateGlobalNonMin(topop, group, switchp)) != VSTATUS_OK) {
				return status;
			}

			if ((status = generateGlobalMin(topop, group, switchp)) != VSTATUS_OK) {
				return status;
			}

			if ((status = generateGlobalMinFull(topop, group, switchp)) != VSTATUS_OK) {
				return status;
			}
		}
	}

	*rebalance = 1;
	routing_recalculated = 1;

	if (smDebugPerf) {
		vs_time_get(&eTime);
		IB_LOG_INFINI_INFO("END DF routing setup; elapsed time(usecs)=", (int)(eTime-sTime));
	}

	return status;
}

static Status_t
_pre_process_discovery(Topology_t *topop, void **outContext)
{
	Status_t status;
	int i;
	DfTopology_t *dfTop = topop->routingModule->data;
	uint8_t bitsForGroup = bitsForInteger(sm_config.dfRouting.groups);
	uint8_t bitsForSwitch = bitsForInteger(sm_config.dfRouting.switchesPerGroup-1);
	uint8_t bitsForHFI  = bitsForInteger(sm_config.dfRouting.nodesPerSwitch);

	if (dfTop) {
		IB_LOG_WARN_FMT(__func__, "Unexpected DF topology data");
		return VSTATUS_OK;
	}

	IB_LOG_INFINI_INFO_FMT(__func__,
			"Dragonfly: groups %d switchesPerGroup %d nodesPerSwitch %d",
			sm_config.dfRouting.groups, sm_config.dfRouting.switchesPerGroup,
			sm_config.dfRouting.nodesPerSwitch);

	status = vs_pool_alloc(&sm_pool, sizeof(DfTopology_t), &topop->routingModule->data);
	if (status != VSTATUS_OK) {
		IB_FATAL_ERROR("_pre_process_discovery: No memory for DF routing module setup, exiting.");
	}
	dfTop = (DfTopology_t*)topop->routingModule->data;
	memset(dfTop, 0, sizeof(DfTopology_t));

	int groupListSize = sizeof(Node_t*) * (sm_config.dfRouting.groups + 1);
	status = vs_pool_alloc(&sm_pool, groupListSize, (void*) &dfTop->group_head);
	if (status != VSTATUS_OK) {
		IB_FATAL_ERROR("_pre_process_discovery: No memory for DF routing module data, exiting.");
	}
	memset(dfTop->group_head, 0, groupListSize);

	status = vs_pool_alloc(&sm_pool, groupListSize, (void*) &dfTop->group_tail);
	if (status != VSTATUS_OK) {
		IB_FATAL_ERROR("_pre_process_discovery: No memory for DF routing module data, exiting.");
	}
	memset(dfTop->group_tail, 0, groupListSize);

	if (!bitset_init(&sm_pool, &dfTop->GlobalLinks, MAX_STL_PORTS+1) ||
		!bitset_init(&sm_pool, &dfTop->LocalLinks, MAX_STL_PORTS+1) ||
		!bitset_init(&sm_pool, &dfTop->ProcessorLinks, MAX_STL_PORTS+1)) {
		IB_FATAL_ERROR("_pre_process_discovery: No memory for DF discovery setup, exiting.");
	}

	dfTop->GroupShift = bitsForSwitch+bitsForHFI;
	dfTop->SwitchShift = bitsForHFI;

	for (i=0;i<bitsForGroup;i++) {
		dfTop->GroupMask |= 1<<i;
	}
	dfTop->GroupMask = dfTop->GroupMask << dfTop->GroupShift;

	for (i=0;i<bitsForSwitch;i++) {
		dfTop->SwitchMask |= 1 <<i;
	}
	dfTop->SwitchMask = dfTop->SwitchMask << dfTop->SwitchShift;

	dfTop->HFIMask = 0;
	for (i=0;i<bitsForHFI;i++) {
		dfTop->HFIMask |= 1 <<i;
	}

	return VSTATUS_OK;
}

static Status_t
_copy(struct _RoutingModule * dest, const struct _RoutingModule * src)
{
	memcpy(dest, src, sizeof(RoutingModule_t));

	// Don't copy routing module data.  This will be setup and compared
	// against old data.
	dest->data = NULL;

	return VSTATUS_OK;
}

static Status_t
_release(RoutingModule_t * rm)
{
	DfTopology_t	*dfTop = (DfTopology_t *)rm->data;

	if (!dfTop)
		return VSTATUS_OK;

	if (dfTop->dfGroupClosure) {
		vs_pool_free(&sm_pool, (void*)dfTop->dfGroupClosure);
		dfTop->dfGroupClosure = NULL;
	}

	if (dfTop->group_head) {
		vs_pool_free(&sm_pool, (void*)dfTop->group_head);
		dfTop->group_head = NULL;
	}

	if (dfTop->group_tail) {
		vs_pool_free(&sm_pool, (void*)dfTop->group_tail);
		dfTop->group_tail = NULL;
	}

	bitset_free(&dfTop->GroupsMissingGlobal);
	bitset_free(&dfTop->ProcessorLinks);
	bitset_free(&dfTop->LocalLinks);
	bitset_free(&dfTop->GlobalLinks);

	vs_pool_free(&sm_pool, (void *)dfTop);
	rm->data = NULL;

	return VSTATUS_OK;
}

static Status_t
_process_xml_config(void)
{
	if ( (sm_config.dfRouting.groups == 0) ||
			(sm_config.dfRouting.switchesPerGroup == 0) ||
			(sm_config.dfRouting.nodesPerSwitch == 0) ) {
		IB_LOG_ERROR_FMT(__func__,
			"Sm routing algorithm dragonfly requires group switches and nodes to be defined");
		return VSTATUS_BAD;
	}

	return VSTATUS_OK;
}

static Status_t
_make_routing_module(RoutingModule_t * rm)
{
	rm->name = "dragonfly";
	rm->funcs.routing_mode = sm_routing_func_routing_mode_hierarchical;
	rm->funcs.pre_process_discovery = _pre_process_discovery;
	rm->funcs.discover_node_port = _discover_node_port;
	rm->funcs.post_process_discovery = _post_process_discovery;
	rm->funcs.get_hierarchical_lid = _get_hierarchical_lid;
	rm->funcs.get_hierarchical_selects = _get_hierarchical_selects;
	rm->funcs.extended_scsc_in_use = sm_routing_func_true;
	rm->funcs.override_in_use = sm_routing_func_true;
	rm->funcs.copy_routing = sm_routing_func_copy_routing_hfts;
	rm->funcs.fill_stl_switch_telemetry_exchange = _fill_stl_switch_telemetry_exchange;
	rm->funcs.setup_xft = _setup_xft;
	rm->funcs.num_routing_scs = _num_routing_scs;
	rm->funcs.select_scsc_map = _select_scsc_map;
	rm->funcs.assign_scs_to_sls = sm_routing_func_assign_scs_to_sls_nonfixedmap;
	rm->funcs.mcast_isolation_required = sm_routing_func_true;
	rm->funcs.needs_routing_recalc = sm_routing_func_needs_routing_recalc_false;
	rm->funcs.can_send_partial_routes = sm_routing_func_false;
	rm->funcs.write_minimal_routes = sm_routing_func_write_minimal_hft_blocks;
	rm->funcs.write_full_routes_LR = sm_routing_func_write_full_hfts_LR;
	rm->funcs.route_old_switch = sm_routing_route_old_switch_hft;
	rm->funcs.handle_fabric_change = _handle_fabric_change;
	rm->release = _release;
	rm->copy = _copy;
	rm->funcs.process_xml_config = _process_xml_config;
	rm->funcs.init_switch_routing = _init_switch_hfts;
	rm->funcs.telemetry_in_use = sm_routing_func_true;
	rm->funcs.init_switches_personalities = _init_switches_personalities;

	return VSTATUS_OK;
}

Status_t
sm_df_init(void)
{
	return sm_routing_addModuleFac("dragonfly", _make_routing_module);
}

