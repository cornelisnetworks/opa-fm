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
//	sm_hierarchical_fattree.c
//
// DESCRIPTION
//	This file contains the implementation of SM hierarchical fattree 
//  Routing related functions.
//
//===========================================================================//

#include "ib_types.h"
#include "sm_l.h"
#include "sm_hierarchical_fattree.h"
#include "inttypes.h"

//************************************  Helper functions starts ************************************


static Status_t dump_hierarchical_fattree_parameters(Topology_t * topop)
{
    HierarchicalFattreeTopology_t * hfTop = (HierarchicalFattreeTopology_t *)topop->routingModule->data;
    if (!hfTop) {
        IB_LOG_ERROR_FMT(__func__, "HierarchicalFattreeTopology configuration is not available. ");
        return VSTATUS_BAD;
    }
    IB_LOG_INFINI_INFO_FMT(__func__, "Hierarchical Fat Tree Shape: ");
    IB_LOG_INFINI_INFO_FMT(__func__, "Tier : %d ", sm_config.hierarchicalFTreeRouting.tierCount);
    IB_LOG_INFINI_INFO_FMT(__func__, "Total Core Groups: %d ", hfTop->maxCoreGroups);
    IB_LOG_INFINI_INFO_FMT(__func__, "Aggregation Switch Per Core Group: %d ", hfTop->maxAggSwitchPerCoreGroups);
    IB_LOG_INFINI_INFO_FMT(__func__, "Edge Switch Per Core Group: %d ", hfTop->maxEdgeSwitchPerCoreGroups);
    IB_LOG_INFINI_INFO_FMT(__func__, "Total Edge Groups: %d ", hfTop->maxEdgeGroups);
    IB_LOG_INFINI_INFO_FMT(__func__, "Aggregation Switch Per Edge Group: %d ", hfTop->maxAggSwitchPerEdgeGroups);
    IB_LOG_INFINI_INFO_FMT(__func__, "Edge Switch Per Edge Group: %d ", hfTop->maxEdgeSwitchPerEdgeGroups);
    IB_LOG_INFINI_INFO_FMT(__func__, "Nodes Per Edge switch: %d ", hfTop->maxNodesPerEdgeSwitch);

    IB_LOG_INFINI_INFO_FMT(__func__, "Bits for Core Groups: %d ", hfTop->bitForCoreGroups);
    IB_LOG_INFINI_INFO_FMT(__func__, "Bits for Aggregation Switch Per Core Group: %d ", hfTop->bitForAggSwitchesInCoreGroups);
    IB_LOG_INFINI_INFO_FMT(__func__, "Bits for Edge Switch Per Core Group: %d ", hfTop->bitForEdgeSwitchesInCoreGroups);
    IB_LOG_INFINI_INFO_FMT(__func__, "Bits for  Edge Groups: %d ", hfTop->bitForEdgeGroups);
    IB_LOG_INFINI_INFO_FMT(__func__, "Bits for Aggregation Switch Per Edge Group: %d ", hfTop->bitForAggSwitchesInEdgeGroups);
    IB_LOG_INFINI_INFO_FMT(__func__, "Bits for Edge Switch Per Edge Group: %d ", hfTop->bitForEdgeSwitchesInEdgeGroups);
    IB_LOG_INFINI_INFO_FMT(__func__, "Bits for  Nodes Per Edge switch: %d ", hfTop->bitForHFIs);

    IB_LOG_INFINI_INFO_FMT(__func__, "Bitmask for group type: 0x%x ", hfTop->groupTypeMask);
    IB_LOG_INFINI_INFO_FMT(__func__, "Bitmask for group index: 0x%x ", hfTop->groupMask);
    IB_LOG_INFINI_INFO_FMT(__func__, "Bitmask for switch type: 0x%x ", hfTop->switchTypeMask);
    IB_LOG_INFINI_INFO_FMT(__func__, "Bitmask for switch index: 0x%x ", hfTop->switchMask);
    IB_LOG_INFINI_INFO_FMT(__func__, "Bitmask for node (HFI) index: 0x%x ", hfTop->hfiMask);

    IB_LOG_INFINI_INFO_FMT(__func__, "Bit shift quantity for group type: 0x%x ", hfTop->groupTypeShift);
    IB_LOG_INFINI_INFO_FMT(__func__, "Bit shift quantity for group index: 0x%x ", hfTop->groupShift);
    IB_LOG_INFINI_INFO_FMT(__func__, "Bit shift quantity for switch type: 0x%x ", hfTop->switchTypeShift);
    IB_LOG_INFINI_INFO_FMT(__func__, "Bit shift quantity for switch index: 0x%x ", hfTop->switchShift);

    return VSTATUS_OK;
}

static void dump_switch_statistics(Topology_t * topop, FattreeSwitch_t * ftSwP)
{
    if (ftSwP->switchp == NULL) {
        return;
    }
    if (ftSwP->switchp->nodeInfo.NodeType != NI_TYPE_SWITCH) {
        IB_LOG_ERROR_FMT(__func__, "Method only supported for switch");
        return;
    }
    if (ftSwP->switchp == NULL) {
        IB_LOG_INFINI_INFO_FMT(__func__, "%s Switch discovery not-completed yet.", sm_nodeDescString(ftSwP->switchp));
    } else {
        IB_LOG_INFINI_INFO_FMT(__func__, "%s Switch discovery completed. Switch index is %d. Connected to CA nodes %s",
            sm_nodeDescString(ftSwP->switchp), ftSwP->swIdx, ftSwP->switchp->processorDownLinks ? "YES" : "NO");

        int i = 0;
        int totalConnectedPorts = 0;
        int totalPortWithPortPersonality = 0;
        bitset_t * links = &ftSwP->switchp->downLinks;

        for (i = bitset_find_first_one(links); i > 0; i = bitset_find_next_one(links, i + 1)) {
            Port_t * pPort = sm_find_port(topop, ftSwP->switchp->index, i);
            if (pPort != NULL) {
                totalConnectedPorts++;
                if (pPort->portData->personality != PP_NONE)
                    totalPortWithPortPersonality++;
                Node_t * neighbor = sm_find_node(topop, pPort->nodeno);
                if (sm_config.hierarchicalFTreeRouting.debug > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_LOW) {
                    IB_LOG_INFINI_INFO_FMT(__func__, "Port--%d"FMT_PN" connected to %s", i, sm_GetLogPortName(pPort), sm_nodeDescString(neighbor));
                }
            } else {
                IB_LOG_ERROR_FMT(__func__, "Switch-%s port-%d is active in downlinks list. But corresponding port not found."
                    "Link discovery error!!!", sm_nodeDescString(ftSwP->switchp), i);
            }
        }

        links = &ftSwP->switchp->upLinks;
        i = 0;

        for (i = bitset_find_first_one(links); i > 0; i = bitset_find_next_one(links, i + 1)) {
            Port_t * pPort = sm_find_port(topop, ftSwP->switchp->index, i);
            if (pPort != NULL) {
                totalConnectedPorts++;
                if (pPort->portData->personality != PP_NONE)
                    totalPortWithPortPersonality++;
                Node_t * neighbor = sm_find_node(topop, pPort->nodeno);
                if (sm_config.hierarchicalFTreeRouting.debug > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_LOW) {
                    IB_LOG_INFINI_INFO_FMT(__func__, "Port--%d"FMT_PN" connected to %s", i, sm_GetLogPortName(pPort), sm_nodeDescString(neighbor));
                }
            } else {
                IB_LOG_ERROR_FMT(__func__, "Switch-%s port-%d is active in uplinks list. But corresponding port not found."
                    "Link discovery error!!", sm_nodeDescString(ftSwP->switchp), i);
            }
        }

        IB_LOG_INFINI_INFO_FMT(__func__, "Switch-%s total connected ports are -%d. Total ports with personality is %d",
            sm_nodeDescString(ftSwP->switchp), totalConnectedPorts, totalPortWithPortPersonality);
    }
}

static void dump_discovery_statistics(Topology_t * topop)
{
    HierarchicalFattreeTopology_t * hfTop = (HierarchicalFattreeTopology_t *)topop->routingModule->data;
    int groupIndex = 0, swIndex = 0;
    int discoveredEdgeGroup = 0, discoveredCoreGroup = 0, discoveredCoreGroupEdgeSwitch = 0;
    int discoveredCoreGroupAggSwitch = 0, discoveredEdgeGroupEdgeSwitch = 0, discoveredEdgeGroupAggSwitch = 0;

    for (groupIndex = 0; groupIndex < hfTop->maxCoreGroups; groupIndex++) {
        for (swIndex = 0; swIndex < hfTop->coreGroupList[groupIndex].totalAggSwitch; swIndex++) {
            if (hfTop->coreGroupList[groupIndex].aggSwitches[swIndex].switchp != NULL)
                discoveredCoreGroupAggSwitch++;
        }
        for (swIndex = 0; swIndex < hfTop->coreGroupList[groupIndex].totalEdgeSwitch; swIndex++) {
            if (hfTop->coreGroupList[groupIndex].edgeSwitches[swIndex].switchp != NULL)
                discoveredCoreGroupEdgeSwitch++;
        }
    }
    for (groupIndex = 0; groupIndex < hfTop->maxEdgeGroups; groupIndex++) {
        for (swIndex = 0; swIndex < hfTop->edgeGroupList[groupIndex].totalAggSwitch; swIndex++) {
            if (hfTop->edgeGroupList[groupIndex].aggSwitches[swIndex].switchp != NULL)
                discoveredEdgeGroupAggSwitch++;
        }
        for (swIndex = 0; swIndex < hfTop->edgeGroupList[groupIndex].totalEdgeSwitch; swIndex++) {
            if (hfTop->edgeGroupList[groupIndex].edgeSwitches[swIndex].switchp != NULL)
                discoveredEdgeGroupEdgeSwitch++;
        }
    }
    IB_LOG_INFINI_INFO_FMT(__func__, "Total core groups discovered is %d."
        "Total switches discovered in core groups: edge switch-%d core switch-%d",
        discoveredCoreGroup, discoveredCoreGroupEdgeSwitch, discoveredCoreGroupAggSwitch);
    IB_LOG_INFINI_INFO_FMT(__func__, "Total edge groups discovered is %d."
        "Total switches discovered in edge groups: edge switch-%d core switch-%d",
        discoveredEdgeGroup, discoveredEdgeGroupEdgeSwitch, discoveredEdgeGroupAggSwitch);
    for (groupIndex = 0; groupIndex < hfTop->maxEdgeGroups; groupIndex++) {
        IB_LOG_INFINI_INFO_FMT(__func__, "Edge Group-%d: Group discovery completed. discoveryStatus is %d",
            hfTop->edgeGroupList[groupIndex].groupIndex, hfTop->edgeGroupList[groupIndex].discoveryStatus);
        for (swIndex = 0; swIndex < hfTop->edgeGroupList[groupIndex].totalAggSwitch; swIndex++) {
            IB_LOG_INFINI_INFO_FMT(__func__, "%d th agg switch statistics is following", swIndex);
            dump_switch_statistics(topop, &hfTop->edgeGroupList[groupIndex].aggSwitches[swIndex]);
        }
        for (swIndex = 0; swIndex < hfTop->edgeGroupList[groupIndex].totalEdgeSwitch; swIndex++) {
            IB_LOG_INFINI_INFO_FMT(__func__, "%d th Edge switch statistics is following", swIndex);
            dump_switch_statistics(topop, &hfTop->edgeGroupList[groupIndex].edgeSwitches[swIndex]);
        }
    }
    for (groupIndex = 0; groupIndex < hfTop->maxCoreGroups; groupIndex++) {
        IB_LOG_INFINI_INFO_FMT(__func__, "Core Group-%d: Group discovery completed. discoveryStatus is %d",
            hfTop->coreGroupList[groupIndex].groupIndex, hfTop->coreGroupList[groupIndex].discoveryStatus);
        for (swIndex = 0; swIndex < hfTop->coreGroupList[groupIndex].totalAggSwitch; swIndex++) {
            IB_LOG_INFINI_INFO_FMT(__func__, "%d th agg switch statistics is following", swIndex);
            dump_switch_statistics(topop, &hfTop->coreGroupList[groupIndex].aggSwitches[swIndex]);
        }
        for (swIndex = 0; swIndex < hfTop->coreGroupList[groupIndex].totalEdgeSwitch; swIndex++) {
            IB_LOG_INFINI_INFO_FMT(__func__, "%d th edge switch statistics is following", swIndex);
            dump_switch_statistics(topop, &hfTop->coreGroupList[groupIndex].edgeSwitches[swIndex]);
        }
    }
}

static boolean _requires_dr(Topology_t * topop, Node_t * switchp)
{
    if (switchp->nodeInfo.NodeType != NI_TYPE_SWITCH)
        return 0;
    return 1;
}

static boolean is_port_valid_for_dest(Topology_t* topop, Node_t* curNodep, int portNum, Node_t* dest)
{
    int swIdx1, swIdx2, swIdx3;
    int newCost, baseCost;
    if (!dest || !curNodep) {
        return FALSE;
    }
    if (dest->nodeInfo.NodeType == NI_TYPE_SWITCH && curNodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {
        swIdx1 = curNodep->swIdx;
        swIdx2 = dest->swIdx;
        baseCost = topop->cost[Index(swIdx1, swIdx2)];
        if (baseCost == Cost_Infinity) {
            return FALSE;
        }
        Port_t * pPort = sm_find_port(topop, curNodep->index, portNum);
        if (sm_valid_port(pPort) && pPort->state > IB_PORT_DOWN) {
            Node_t * neighbor = sm_find_node(topop, pPort->nodeno);
            if (!neighbor) {
                return FALSE;
            }
            swIdx3 = neighbor->swIdx;
            newCost = topop->cost[Index(swIdx2, swIdx3)];
            return newCost < baseCost;
        }
    }
    return FALSE;
}

static boolean is_port_valid_for_group(Topology_t* topop, Node_t* curNodep, int portNum, Group_t* destGroup, boolean checkAggs, boolean checkEdges)
{
    int i;

    if (curNodep->nodeInfo.NodeType != NI_TYPE_SWITCH)
        return FALSE;

    if (checkEdges) {
        for (i = 0; i < destGroup->totalEdgeSwitch; i++) {
            if (!destGroup->edgeSwitches[i].switchp)
                continue;
            if (!is_port_valid_for_dest(topop, curNodep, portNum, destGroup->edgeSwitches[i].switchp))
                return FALSE;
        }
    }

    if (checkAggs) {
        for (i = 0; i < destGroup->totalAggSwitch; i++) {
            if (!destGroup->aggSwitches[i].switchp)
                continue;
            if (!is_port_valid_for_dest(topop, curNodep, portNum, destGroup->aggSwitches[i].switchp))
                return FALSE;
        }
    }

    return TRUE;
}

//edge to core group presents a special case where 1 port may not get us closer for all switches in the core group from the edge group
//this occurs when a tier 1 switch in an edge group is connected to multiple tier 2 switches in the same core group (only occurs in 3 tier trees)
static boolean is_port_valid_for_group_to_core(Topology_t* topop, Node_t* curNodep, int portNum, Group_t* destGroup, boolean checkAggs, boolean checkEdges)
{
    int i;
    boolean foundTier2 = FALSE;

    if (curNodep->nodeInfo.NodeType != NI_TYPE_SWITCH)
        return FALSE;

    if (checkEdges) {
        for (i = 0; i < destGroup->totalEdgeSwitch; i++) {
            if (!destGroup->edgeSwitches[i].switchp)
                continue;
            if (is_port_valid_for_dest(topop, curNodep, portNum, destGroup->edgeSwitches[i].switchp)) {
                foundTier2 = TRUE;
                break;
            }
        }
        if (!foundTier2)
            return FALSE;
    }

    if (checkAggs) {
        for (i = 0; i < destGroup->totalAggSwitch; i++) {
            if (!destGroup->aggSwitches[i].switchp)
                continue;
            if (!is_port_valid_for_dest(topop, curNodep, portNum, destGroup->aggSwitches[i].switchp))
                return FALSE;
        }
    }

    return TRUE;
}

//=================================== Helper functions ends ===================================

//**************************** opafm.xml related functions starts *****************************
static Status_t _process_xml_config(void)
{
    if (sm_config.lid_strategy != LID_STRATEGY_HIERARCHICAL) {
        IB_FATAL_ERROR("Routing module: ftroutebygroup requires LID_STRATEGY_HIERARCHICAL");
    }
    if (sm_config.hierarchicalFTreeRouting.tierCount < 1 || 
        sm_config.hierarchicalFTreeRouting.tierCount > MAX_HIERARCHICAL_FATTREE_TIER) {
        IB_LOG_ERROR_FMT(__func__, "Sm routing algorithm ftroutebygroup requires TierCount setting between 1 and %d", 
            MAX_HIERARCHICAL_FATTREE_TIER);
        return VSTATUS_BAD;
    }
    // Validate core group parameters
    if ((sm_config.hierarchicalFTreeRouting.coreGroups > (MAX_GROUPS >>1))) {
        IB_LOG_ERROR_FMT(__func__, "Sm routing algorithm ftroutebygroup can not accommodate more than %d core group.", 
            (MAX_GROUPS >>1));
        return VSTATUS_BAD;
    }
    if ((sm_config.hierarchicalFTreeRouting.tierCount == 3) && (sm_config.hierarchicalFTreeRouting.coreGroups == 0)) {
        IB_LOG_ERROR_FMT(__func__, "Sm routing algorithm ftroutebygroup requires at least one core group for tier 3 hierarchical fat tree.");
        return VSTATUS_BAD;
    }
    // todo: add  additional check to prohibit core group numbers and switch counts to become more than what HLID can accommodate
    // Non zero aggSwitchPerCoreGroups is required for tier 4 fattree to connect the edge switches in the core group
    if ((sm_config.hierarchicalFTreeRouting.tierCount == 4) && (sm_config.hierarchicalFTreeRouting.aggSwitchPerCoreGroups == 0)) {
        IB_LOG_ERROR_FMT(__func__, "Sm routing algorithm ftroutebygroup requires non zero aggregation switch per core "
            "group for tier 4 hierarchical fat tree.");
        return VSTATUS_BAD;
    }
    if ((sm_config.hierarchicalFTreeRouting.aggSwitchPerCoreGroups > (MAX_SWITCH_IN_GROUPS >>1))) {
        IB_LOG_ERROR_FMT(__func__, "Sm routing algorithm ftroutebygroup can not accommodate more than %d aggregation "
            "switches per core group.", (MAX_SWITCH_IN_GROUPS >>1));
        return VSTATUS_BAD;
    }
    if ((sm_config.hierarchicalFTreeRouting.edgeSwitchPerCoreGroups > (MAX_SWITCH_IN_GROUPS >>1))) {
        IB_LOG_ERROR_FMT(__func__, "Sm routing algorithm ftroutebygroup can not accommodate more than %d "
            "edge switches per core group.", (MAX_SWITCH_IN_GROUPS >>1));
        return VSTATUS_BAD;
    }
    //========================================================Validate edge group parameters===========================================================
    if ((sm_config.hierarchicalFTreeRouting.edgeGroups > (MAX_GROUPS >>1))) {
        IB_LOG_ERROR_FMT(__func__, "Sm routing algorithm ftroutebygroup can not accommodate more than %d edge groups.", 
            (MAX_GROUPS >>1));
        return VSTATUS_BAD;
    }
    if ((sm_config.hierarchicalFTreeRouting.edgeGroups == 0)) {
        IB_LOG_ERROR_FMT(__func__, "Sm routing algorithm ftroutebygroup requires non zero edge group for hierarchical fat tree.");
        return VSTATUS_BAD;
    }
    if (sm_config.hierarchicalFTreeRouting.edgeSwitchPerEdgeGroups == 0) {
        IB_LOG_ERROR_FMT(__func__, "Sm routing algorithm ftroutebygroup requires non zero edge switch per edge group for hierarchical fat tree.");
        return VSTATUS_BAD;
    }
    if ((sm_config.hierarchicalFTreeRouting.aggSwitchPerEdgeGroups > (MAX_SWITCH_IN_GROUPS >>1))) {
        IB_LOG_ERROR_FMT(__func__, "Sm routing algorithm ftroutebygroup can not accommodate more than %d aggregation "
            "switches per edge group.", (MAX_SWITCH_IN_GROUPS >>1));
        return VSTATUS_BAD;
    }
    if ((sm_config.hierarchicalFTreeRouting.edgeSwitchPerEdgeGroups > (MAX_SWITCH_IN_GROUPS >>1))) {
        IB_LOG_ERROR_FMT(__func__, "Sm routing algorithm ftroutebygroup can not accommodate more than %d edge switches per edge group.", 
            (MAX_SWITCH_IN_GROUPS >>1));
        return VSTATUS_BAD;
    }
    // For tier count is > 2, agg switch is mandatory for connecting to next tiers.
    if ((sm_config.hierarchicalFTreeRouting.tierCount == 2) && (sm_config.hierarchicalFTreeRouting.aggSwitchPerEdgeGroups == 0)) { 
        IB_LOG_ERROR_FMT(__func__, "Sm routing algorithm ftroutebygroup requires non zero agg switch per edge group for 2 tier hierarchical fat tree.");
        return VSTATUS_BAD;
    }
    if ((sm_config.hierarchicalFTreeRouting.tierCount == 1) && (sm_config.hierarchicalFTreeRouting.aggSwitchPerEdgeGroups > 0)) {
        IB_LOG_ERROR_FMT(__func__, "Sm routing algorithm ftroutebygroup requires zero agg switch per edge group for tier-1 hierarchical fat tree.");
        return VSTATUS_BAD;
    }
    if ((sm_config.hierarchicalFTreeRouting.tierCount == 1) && (sm_config.hierarchicalFTreeRouting.edgeSwitchPerEdgeGroups != 1)) {
        IB_LOG_ERROR_FMT(__func__, "Sm routing algorithm ftroutebygroup requires only 1 edge switch per edge group for tier-1 hierarchical fat tree.");
        return VSTATUS_BAD;
    }

    if (sm_config.hierarchicalFTreeRouting.nodesPerEdgeSwitch == 0) {
        IB_LOG_WARN_FMT(__func__, "Sm routing algorithm ftroutebygroup with 0 nodes per edge switch implies no nodes in the system.");
    }
    // The following processing required for synchronizing the configuration with the discovery module
    if (sm_config.hierarchicalFTreeRouting.tierCount == 3) {
        sm_config.hierarchicalFTreeRouting.edgeSwitchPerCoreGroups = 
            (sm_config.hierarchicalFTreeRouting.aggSwitchPerEdgeGroups/sm_config.hierarchicalFTreeRouting.coreGroups) * sm_config.hierarchicalFTreeRouting.edgeGroups;
    }
    if ((sm_config.hierarchicalFTreeRouting.tierCount == 2) && 
        ((sm_config.hierarchicalFTreeRouting.coreGroups != 0) || (sm_config.hierarchicalFTreeRouting.aggSwitchPerCoreGroups != 0) || 
        (sm_config.hierarchicalFTreeRouting.edgeSwitchPerCoreGroups != 0))) {
        IB_LOG_WARN_FMT(__func__, "Sm routing algorithm ftroutebygroup with 2 tier hierarchical fat tree does not require non zero core groups,"
            "agg switch per core group and edge switch per core group.");
    }
    if (sm_config.telem_exchange.enable && !sm_config.cong_exchange.enable) {
        IB_LOG_ERROR_FMT(__func__, "Telemetry exchange requires congestion exchange to be enabled.");
        return VSTATUS_BAD;
    }
    return VSTATUS_OK;
}

//====================================== opafm.xml related functions ends ========================================================================


// ***************** Hierarchical fattree topology initialization related functions starts ********************************************************

static Status_t compute_hlid_bits(Topology_t * topop, HierarchicalFattreeTopology_t * hfTop)
{
    if (hfTop == NULL)
        return VSTATUS_BAD;
    Status_t status = VSTATUS_OK;

    // Set the required bits for different sub fields in HLID. In case of both 9B and 16B support we may add extra condition here.
    hfTop->bitForHFIs = HLID_HFI_BITS_16B;
    hfTop->bitForCoreGroups = HLID_GROUP_BITS_16B - 1;
    hfTop->bitForEdgeSwitchesInCoreGroups = HLID_SWITCH_IN_GROUP_BITS_16B - 1;
    hfTop->bitForAggSwitchesInCoreGroups = HLID_SWITCH_IN_GROUP_BITS_16B - 1;
    hfTop->bitForEdgeGroups = HLID_GROUP_BITS_16B - 1;
    hfTop->bitForEdgeSwitchesInEdgeGroups = HLID_SWITCH_IN_GROUP_BITS_16B - 1;
    hfTop->bitForAggSwitchesInEdgeGroups = HLID_SWITCH_IN_GROUP_BITS_16B - 1;

    if (MAX_HLID_BITS < (HLID_HFI_BITS_16B + HLID_SWITCH_IN_GROUP_BITS_16B + HLID_GROUP_BITS_16B + HLID_TRAFFIC_TYPE_BITS_16B)) {
        IB_FATAL_ERROR("compute_hlid_bits: Total bits required for HFI, SWITCH_IN_GROUPS,GROUPS and TRAFFIC TYPE is more than available bits in HLID bits");
        status = VSTATUS_BAD;
    }

    hfTop->maxCoreGroups = sm_config.hierarchicalFTreeRouting.coreGroups; 
    hfTop->maxAggSwitchPerCoreGroups = sm_config.hierarchicalFTreeRouting.aggSwitchPerCoreGroups; 
    hfTop->maxEdgeSwitchPerCoreGroups = sm_config.hierarchicalFTreeRouting.edgeSwitchPerCoreGroups;
    hfTop->maxEdgeGroups = sm_config.hierarchicalFTreeRouting.edgeGroups;
    if (sm_config.hierarchicalFTreeRouting.tierCount == 3) { 
        //If this is a 3 tier fattree then the tier 2 switches are considered as part of core group. 
        hfTop->maxAggSwitchPerEdgeGroups = 0;
    } else {
        hfTop->maxAggSwitchPerEdgeGroups = sm_config.hierarchicalFTreeRouting.aggSwitchPerEdgeGroups;
    }
    hfTop->maxEdgeSwitchPerEdgeGroups = sm_config.hierarchicalFTreeRouting.edgeSwitchPerEdgeGroups;
    hfTop->maxNodesPerEdgeSwitch = sm_config.hierarchicalFTreeRouting.nodesPerEdgeSwitch;
    
    int totalUsedBitsInHlid = HLID_HFI_BITS_16B + HLID_SWITCH_IN_GROUP_BITS_16B + HLID_GROUP_BITS_16B;
    uint32_t maxHlid = (1 << totalUsedBitsInHlid) - 1 ; 
    
    if (sm_config.max_supported_lid < maxHlid) {
        if (sm_config.hierarchicalFTreeRouting.debug > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_LOW) {
            IB_LOG_ERROR_FMT(__func__, " Maximum supported LID (configured as 0x%x) is less than required (0x%x) "
                "for hierarchical fattree topology.", sm_config.max_supported_lid,  maxHlid);
        }
        IB_FATAL_ERROR("compute_hlid_bits: Maximum supported LID is less than required for hierarchical fattree topology. Exiting.");
    }

    return status;
}

static void compute_hlid_mask_and_bit_shifts(HierarchicalFattreeTopology_t * hfTop)
{
    // hfi's do not need to shift as they are placed at the rightmost bits
    hfTop->switchShift = hfTop->bitForHFIs;
    // bits required for agg and edge switches in a group are same.
    hfTop->switchTypeShift = hfTop->bitForHFIs + hfTop->bitForAggSwitchesInCoreGroups; 
    hfTop->groupShift = hfTop->switchTypeShift + 1;
    // bits required for agg and edge groups are same.
    hfTop->groupTypeShift = hfTop->groupShift + hfTop->bitForCoreGroups; 

    hfTop->hfiMask = (1 << HLID_HFI_BITS_16B) - 1;
    hfTop->switchMask = ((1 << (HLID_SWITCH_IN_GROUP_BITS_16B - 1)) - 1) << hfTop->switchShift;
    hfTop->switchTypeMask = 1 << hfTop->switchTypeShift;
    hfTop->groupMask = ((1 << (HLID_GROUP_BITS_16B - 1)) - 1) << hfTop->groupShift;
    hfTop->groupTypeMask = 1 << hfTop->groupTypeShift;
}

static Status_t initialize_groups(Topology_t * topop, HierarchicalFattreeTopology_t * hfTop)
{
    Status_t status;
    int groupIndex = 0;
    int swIndex = 0;
    int coreGroupListSize = sizeof(Group_t)  * hfTop->maxCoreGroups + 1;
    //Allocate memory for core group data structures
    // In case of a 2 tier fattree coreGroupListSize will be zero. Hence only allocate if coreGroupListSize > 0
    if (coreGroupListSize > 0) { 
        status = vs_pool_alloc(&sm_pool, coreGroupListSize, (void *)&hfTop->coreGroupList);
        if (status != VSTATUS_OK) {
            IB_FATAL_ERROR("initialize_groups: No memory for hierarchical fattree coreGroupList, exiting.");
            return status;
        }
        // Initialize data structure for every core group
        for (groupIndex = 0; groupIndex < hfTop->maxCoreGroups; groupIndex++) {
            hfTop->coreGroupList[groupIndex].groupIndex = groupIndex + 1;
            hfTop->coreGroupList[groupIndex].groupType = GROUP_TYPE_CORE;
            hfTop->coreGroupList[groupIndex].totalAggSwitch = hfTop->maxAggSwitchPerCoreGroups;
            hfTop->coreGroupList[groupIndex].totalEdgeSwitch = hfTop->maxEdgeSwitchPerCoreGroups;
            if (hfTop->coreGroupList[groupIndex].totalEdgeSwitch > 0) {
                status = vs_pool_alloc(&sm_pool,
                                       sizeof(FattreeSwitch_t)  * hfTop->coreGroupList[groupIndex].totalEdgeSwitch,
                                       (void *)&hfTop->coreGroupList[groupIndex].edgeSwitches);
                if (status != VSTATUS_OK) {
                    IB_FATAL_ERROR("initialize_groups: No memory for hierarchical fattree core group edgeSwitches.");
                    return status;
                }
                for (swIndex = 0; swIndex < hfTop->coreGroupList[groupIndex].totalEdgeSwitch; swIndex++) {
                    hfTop->coreGroupList[groupIndex].edgeSwitches[swIndex].switchp = NULL;
                }

            }
            if (hfTop->coreGroupList[groupIndex].totalAggSwitch > 0) {
                status = vs_pool_alloc(&sm_pool,
                                       sizeof(FattreeSwitch_t)  * hfTop->coreGroupList[groupIndex].totalAggSwitch,
                                       (void *)&hfTop->coreGroupList[groupIndex].aggSwitches);
                if (status != VSTATUS_OK) {
                    IB_LOG_ERROR_FMT(__func__, "Failed to allocate memory for core group-%d aggswitch. "
                        "Aggswitch count is -%d", groupIndex, hfTop->coreGroupList[groupIndex].totalAggSwitch);
                    return status;
                }
                for (swIndex = 0; swIndex < hfTop->coreGroupList[groupIndex].totalAggSwitch; swIndex++) {
                    hfTop->coreGroupList[groupIndex].aggSwitches[swIndex].switchp = NULL;
                }
            }
        }
    }
    // Initialize memory for edge groups
    int edgeGroupListSize = sizeof(Group_t)  * hfTop->maxEdgeGroups; 
    status = vs_pool_alloc(&sm_pool, edgeGroupListSize, (void *)&hfTop->edgeGroupList);
    if (status != VSTATUS_OK) {
        IB_FATAL_ERROR("initialize_groups: No memory for hierarchical fattree edge group data.");
        return status;
    }
    //Initialize data structure for every edge group
    for (groupIndex = 0; groupIndex < hfTop->maxEdgeGroups; groupIndex++) {
        hfTop->edgeGroupList[groupIndex].groupIndex = groupIndex + 1;
        hfTop->edgeGroupList[groupIndex].groupType = GROUP_TYPE_EDGE;
        hfTop->edgeGroupList[groupIndex].totalAggSwitch = hfTop->maxAggSwitchPerEdgeGroups;
        hfTop->edgeGroupList[groupIndex].totalEdgeSwitch = hfTop->maxEdgeSwitchPerEdgeGroups;
        // edgeSwitch per edge group must be non zero. Hence no pre-allocation check is necessary for totalEdgeSwitch
        status = vs_pool_alloc(&sm_pool,
                               sizeof(FattreeSwitch_t)  * hfTop->edgeGroupList[groupIndex].totalEdgeSwitch,
                               (void *)&hfTop->edgeGroupList[groupIndex].edgeSwitches);
        if (status != VSTATUS_OK) {
            IB_FATAL_ERROR("initialize_groups: No memory for hierarchical fattree edge group edgeSwitches.");
            return status;
        }
        int swIndex = 0;
        if (hfTop->edgeGroupList[groupIndex].totalEdgeSwitch > 0) {
            status = vs_pool_alloc(&sm_pool,
                                   sizeof(FattreeSwitch_t)  * hfTop->edgeGroupList[groupIndex].totalEdgeSwitch,
                                   (void *)&hfTop->edgeGroupList[groupIndex].edgeSwitches);
            if (status != VSTATUS_OK) {
                IB_FATAL_ERROR("initialize_groups: No memory for hierarchical fattree edge group edgeSwitches.");
                return status;
            }
            for (swIndex = 0; swIndex < hfTop->edgeGroupList[groupIndex].totalEdgeSwitch; swIndex++) {
                hfTop->edgeGroupList[groupIndex].edgeSwitches[swIndex].switchp = NULL;
            }
        }

        if (hfTop->edgeGroupList[groupIndex].totalAggSwitch > 0) {
            status = vs_pool_alloc(&sm_pool,
                                   sizeof(FattreeSwitch_t)  * hfTop->edgeGroupList[groupIndex].totalAggSwitch,
                                   (void *)&hfTop->edgeGroupList[groupIndex].aggSwitches);
            if (status != VSTATUS_OK) {
                IB_FATAL_ERROR("initialize_groups: No memory for hierarchical fattree edge group aggSwitches.");
                return status;
            }
            for (swIndex = 0; swIndex < hfTop->edgeGroupList[groupIndex].totalAggSwitch; swIndex++) {
                hfTop->edgeGroupList[groupIndex].aggSwitches[swIndex].switchp = NULL;
            }
        }
    }
    return status;
}

static Status_t _pre_process_discovery(Topology_t * topop, void ** outContext)
{
    Status_t status = VSTATUS_OK;
    if (sm_config.hierarchicalFTreeRouting.debug > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_MEDIUM) {
        IB_LOG_INFINI_INFO_FMT(__func__, "Pre-processing hierarchical fattree topology discovery started.");
    }
    HierarchicalFattreeTopology_t * hfTop = (HierarchicalFattreeTopology_t *)topop->routingModule->data;
    if (!hfTop) {
        status = vs_pool_alloc(&sm_pool, sizeof(HierarchicalFattreeTopology_t), &topop->routingModule->data);
        if (status != VSTATUS_OK) {
            IB_FATAL_ERROR("_pre_process_discovery: No memory for hierarchical fattree routing module setup.");
            return status;
        }
        hfTop = (HierarchicalFattreeTopology_t *)topop->routingModule->data;
        memset(hfTop, 0, sizeof(HierarchicalFattreeTopology_t));
        status = compute_hlid_bits(topop, hfTop);
        if (status != VSTATUS_OK) {
            IB_FATAL_ERROR("_pre_process_discovery: Error in computing HLID bits for hierarchical fattree.");
            return status;
        }
        compute_hlid_mask_and_bit_shifts(hfTop);
        status = initialize_groups(topop, hfTop);
        if (sm_config.hierarchicalFTreeRouting.debug)
            dump_hierarchical_fattree_parameters(topop);
    }
    if (sm_config.hierarchicalFTreeRouting.debug > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_MEDIUM) {
        IB_LOG_INFINI_INFO_FMT(__func__, "Pre-processing hierarchical fattree topology discovery completed.\n"
            "Routing module name is %s, Routing module pointer is %p "
            "routing module data pointer is %p.", topop->routingModule->name, topop->routingModule, topop->routingModule->data);
    }
    return status;
}

static void _delete_node(Node_t * switchp)
{
    return;
}

static Status_t _release(RoutingModule_t * rm)
{
    if (sm_config.hierarchicalFTreeRouting.debug > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_MEDIUM) {
        IB_LOG_INFINI_INFO_FMT(__func__, "Releasing routing module-%s, Routing module pointer is %p "
            "routing module data pointer is %p ", rm->name, rm, rm->data);
    }
    HierarchicalFattreeTopology_t * hfTop = (HierarchicalFattreeTopology_t *)rm->data;
    if (hfTop == NULL) {
        if (sm_config.hierarchicalFTreeRouting.debug > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_LOW) {
            IB_LOG_INFINI_INFO_FMT(__func__, "Routing module data is null. Released topology %s ", rm->name);
        }
        rm->data = NULL;
        return VSTATUS_OK;
    }
    int groupIndex = 0;
    if (hfTop->coreGroupList) {
        for (groupIndex = 0; groupIndex < hfTop->maxCoreGroups; groupIndex++) {
            int swIndex = 0;
            if (hfTop->coreGroupList[groupIndex].aggSwitches) {
                for (swIndex = 0; swIndex < hfTop->maxAggSwitchPerCoreGroups; swIndex++) {
                    if (hfTop->coreGroupList[groupIndex].aggSwitches[swIndex].switchp)
                        _delete_node(hfTop->coreGroupList[groupIndex].aggSwitches[swIndex].switchp);
                }
                (void)vs_pool_free(&sm_pool, hfTop->coreGroupList[groupIndex].aggSwitches);
                hfTop->coreGroupList[groupIndex].aggSwitches = NULL;
            }
            if (hfTop->coreGroupList[groupIndex].edgeSwitches) {
                for (swIndex = 0; swIndex < hfTop->maxEdgeSwitchPerCoreGroups; swIndex++) {
                    if (hfTop->coreGroupList[groupIndex].edgeSwitches[swIndex].switchp)
                        _delete_node(hfTop->coreGroupList[groupIndex].edgeSwitches[swIndex].switchp);
                }
                (void)vs_pool_free(&sm_pool, hfTop->coreGroupList[groupIndex].edgeSwitches);
                hfTop->coreGroupList[groupIndex].edgeSwitches = NULL;
            }
        }
        vs_pool_free(&sm_pool, hfTop->coreGroupList);
        hfTop->coreGroupList = NULL;
    }
    if (hfTop->edgeGroupList) {
        for (groupIndex = 0; groupIndex < hfTop->maxEdgeGroups; groupIndex++) {
            int swIndex = 0;
            if (hfTop->edgeGroupList[groupIndex].aggSwitches) {
                for (swIndex = 0; swIndex < hfTop->maxAggSwitchPerEdgeGroups; swIndex++) {
                    if (hfTop->edgeGroupList[groupIndex].aggSwitches[swIndex].switchp)
                        _delete_node(hfTop->edgeGroupList[groupIndex].aggSwitches[swIndex].switchp);
                }
                (void)vs_pool_free(&sm_pool, hfTop->edgeGroupList[groupIndex].aggSwitches);
                hfTop->edgeGroupList[groupIndex].aggSwitches = NULL;
            }
            if (hfTop->edgeGroupList[groupIndex].edgeSwitches) {
                for (swIndex = 0; swIndex < hfTop->maxEdgeSwitchPerEdgeGroups; swIndex++) {
                    if (hfTop->edgeGroupList[groupIndex].edgeSwitches[swIndex].switchp)
                        _delete_node(hfTop->edgeGroupList[groupIndex].edgeSwitches[swIndex].switchp);
                }
                (void)vs_pool_free(&sm_pool, hfTop->edgeGroupList[groupIndex].edgeSwitches);
                hfTop->edgeGroupList[groupIndex].edgeSwitches = NULL;
            }
        }
        vs_pool_free(&sm_pool, hfTop->edgeGroupList);
        hfTop->edgeGroupList = NULL;
    }
    if (hfTop) {
        vs_pool_free(&sm_pool, hfTop);
        hfTop = NULL;
    }
    rm->data = NULL;
    if (sm_config.hierarchicalFTreeRouting.debug) {
        IB_LOG_INFINI_INFO_FMT(__func__, "Released routing module-%s", rm->name);
    }
}

static Status_t _copy(struct _RoutingModule * dest, const struct _RoutingModule * src)
{
    Status_t status = VSTATUS_OK;
    HierarchicalFattreeTopology_t * srcData = (HierarchicalFattreeTopology_t *)src->data;
    HierarchicalFattreeTopology_t * destData;

    if (sm_config.hierarchicalFTreeRouting.debug > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_MEDIUM) {
        IB_LOG_INFINI_INFO_FMT(__func__, "Copying routing module-%s", src->name);
    }

    memcpy(dest, src, sizeof(RoutingModule_t));
    dest->data = NULL;

    if (!srcData)
        return VSTATUS_OK;

    status = vs_pool_alloc(&sm_pool, sizeof(HierarchicalFattreeTopology_t), (void *)&dest->data);
    if (status != VSTATUS_OK) {
        IB_FATAL_ERROR("_copy: No memory for hierarchical fattree routing module setup.");
        return status;
    }

    destData = (HierarchicalFattreeTopology_t *)dest->data;
    memset(destData, 0, sizeof(HierarchicalFattreeTopology_t));
    memcpy(destData, srcData, sizeof(HierarchicalFattreeTopology_t));
    destData->coreGroupList = NULL;
    destData->edgeGroupList = NULL;
    status = initialize_groups(sm_topop, destData);

    return status;
}

//=================== Hierarchical fattree topology initialization related functions ends ===================================================

//***************** Hierarchical fattree topology discovery related functions starts ********************************************************

static Status_t _discover_node(Topology_t * topop, Node_t * nodep, void * context)
{
    if (topop->maxTier > sm_config.hierarchicalFTreeRouting.tierCount) {
        IB_LOG_ERROR_FMT(__func__, "Tier count in the discovered hierarchical fattree topology is more than the configured tier count.");
        return VSTATUS_BAD;
    }
    HierarchicalFattreeTopology_t * hfTop = (HierarchicalFattreeTopology_t *)topop->routingModule->data;
    if (hfTop == NULL) {
        IB_LOG_ERROR_FMT(__func__, " Routing module data is null");
        return VSTATUS_BAD;
    }

    if ((nodep->nodeInfo.NodeType != NI_TYPE_SWITCH) || !nodep->personality) {
        return VSTATUS_OK;
    }
    if (sm_config.hierarchicalFTreeRouting.debug > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_MEDIUM) {
        IB_LOG_INFINI_INFO_FMT(__func__, "Started discovery of node-%s {%s}. Group Prim Index %d, "
            "group sec Index %d, prim sw index %d, sec sw index %d",
            sm_nodeDescString(nodep), StlChipPersonalityToText(nodep->personality),
            nodep->group.primary.index, nodep->group.secondary.index, nodep->group.primary.swIndex, nodep->group.secondary.swIndex);
    }
    ASSERT(topop->maxTier == sm_config.hierarchicalFTreeRouting.tierCount);
    if (topop->maxTier == 3) {
        if (nodep->personality == CP_TIER_TREE_EDGE_SWITCH) {
            ASSERT((nodep->group.primary.index+1) > 0);
            ASSERT((nodep->group.primary.index+1) <= hfTop->maxEdgeGroups);
            ASSERT(nodep->group.primary.swIndex > 0);
            ASSERT(nodep->group.primary.swIndex <= hfTop->maxEdgeSwitchPerEdgeGroups);
            hfTop->edgeGroupList[nodep->group.primary.index].edgeSwitches[nodep->group.primary.swIndex - 1].switchp = nodep;
            hfTop->edgeGroupList[nodep->group.primary.index].edgeSwitches[nodep->group.primary.swIndex - 1].swIdx = 
                nodep->group.primary.swIndex;
            hfTop->edgeGroupList[nodep->group.primary.index].edgeSwitches[nodep->group.primary.swIndex - 1].swType = GROUP_BIT_SW_TYP_EDGE;
            hfTop->edgeGroupList[nodep->group.primary.index].edgeSwitches[nodep->group.primary.swIndex - 1].groupType = GROUP_TYPE_EDGE;
            hfTop->edgeGroupList[nodep->group.primary.index].edgeSwitches[nodep->group.primary.swIndex - 1].groupIndex = 
                nodep->group.primary.index + 1;
            nodep->routingData = &hfTop->edgeGroupList[nodep->group.primary.index].edgeSwitches[nodep->group.primary.swIndex - 1];
            hfTop->edgeGroupList[nodep->group.primary.index].discoveryStatus = TRUE;
        } else if (nodep->personality == CP_TIER_TREE_AGG_SWITCH) {
            // use the secondary group index and secondary switch index.
            // switch index - 1 will give array index. But the sw index starts from 1 for lid. so 1 need to be added.
            ASSERT((nodep->group.secondary.index+1) > 0);
            ASSERT((nodep->group.secondary.index+1) <= hfTop->maxCoreGroups);
            ASSERT(nodep->group.secondary.swIndex > 0);
            ASSERT(nodep->group.secondary.swIndex <= hfTop->maxEdgeSwitchPerCoreGroups);
            hfTop->coreGroupList[nodep->group.secondary.index].edgeSwitches[nodep->group.secondary.swIndex - 1].swIdx = 
                nodep->group.secondary.swIndex;
            hfTop->coreGroupList[nodep->group.secondary.index].edgeSwitches[nodep->group.secondary.swIndex - 1].switchp = nodep;
            hfTop->coreGroupList[nodep->group.secondary.index].edgeSwitches[nodep->group.secondary.swIndex - 1].swType = GROUP_BIT_SW_TYP_EDGE;
            hfTop->coreGroupList[nodep->group.secondary.index].edgeSwitches[nodep->group.secondary.swIndex - 1].groupType = GROUP_TYPE_CORE;
            hfTop->coreGroupList[nodep->group.secondary.index].edgeSwitches[nodep->group.secondary.swIndex - 1].groupIndex = 
                nodep->group.secondary.index + 1;
            hfTop->coreGroupList[nodep->group.secondary.index].edgeSwitches[nodep->group.secondary.swIndex - 1].secondaryGroupType = GROUP_TYPE_EDGE;
            hfTop->coreGroupList[nodep->group.secondary.index].edgeSwitches[nodep->group.secondary.swIndex - 1].secondaryGroupIndex = 
                nodep->group.primary.index + 1;
            nodep->routingData = &hfTop->coreGroupList[nodep->group.secondary.index].edgeSwitches[nodep->group.secondary.swIndex - 1];
            hfTop->coreGroupList[nodep->group.secondary.index].discoveryStatus = TRUE;
        } else if (nodep->personality == CP_TIER_TREE_CORE_SWITCH) {
            // take primary group index and primary switch index
            // switch index - 64 will give array index. But the sw index starts from 1 for lid. so 1 need to be added.
            ASSERT((nodep->group.primary.index+1) > 0);
            ASSERT((nodep->group.primary.index+1) <= hfTop->maxCoreGroups);
            ASSERT((nodep->group.primary.swIndex - (MAX_SWITCH_IN_GROUPS >> 1) + 1) > 0);
            ASSERT((nodep->group.primary.swIndex - (MAX_SWITCH_IN_GROUPS >> 1) + 1) <= hfTop->maxAggSwitchPerCoreGroups);
            hfTop->coreGroupList[nodep->group.primary.index].aggSwitches[nodep->group.primary.swIndex - (MAX_SWITCH_IN_GROUPS >> 1)].swIdx = 
                nodep->group.primary.swIndex - (MAX_SWITCH_IN_GROUPS >> 1) + 1;
            hfTop->coreGroupList[nodep->group.primary.index].aggSwitches[nodep->group.primary.swIndex - (MAX_SWITCH_IN_GROUPS >> 1)].switchp = nodep;
            hfTop->coreGroupList[nodep->group.primary.index].aggSwitches[nodep->group.primary.swIndex - (MAX_SWITCH_IN_GROUPS >> 1)].swType = GROUP_BIT_SW_TYP_AGG;
            hfTop->coreGroupList[nodep->group.primary.index].aggSwitches[nodep->group.primary.swIndex - (MAX_SWITCH_IN_GROUPS >> 1)].groupType = GROUP_TYPE_CORE;
            hfTop->coreGroupList[nodep->group.primary.index].aggSwitches[nodep->group.primary.swIndex - (MAX_SWITCH_IN_GROUPS >> 1)].groupIndex = 
                nodep->group.primary.index + 1;
            nodep->routingData = &hfTop->coreGroupList[nodep->group.primary.index].aggSwitches[nodep->group.primary.swIndex - (MAX_SWITCH_IN_GROUPS >> 1)];
            hfTop->coreGroupList[nodep->group.primary.index].discoveryStatus = TRUE;
        } else {
            IB_LOG_ERROR_FMT(__func__, "Unknown switch personality in 3 tier hierarchical fattree topology. Node: %s personality: %d", 
                sm_nodeDescString(nodep), nodep->personality);
            return VSTATUS_BAD;
        }
    } else if (topop->maxTier == 2) {
        if (nodep->personality == CP_TIER_TREE_EDGE_SWITCH) {
            ASSERT((nodep->group.primary.index+1) > 0);
            ASSERT((nodep->group.primary.index+1) <= hfTop->maxEdgeGroups);
            ASSERT(nodep->group.primary.swIndex > 0);
            ASSERT(nodep->group.primary.swIndex <= hfTop->maxEdgeSwitchPerEdgeGroups);
            hfTop->edgeGroupList[nodep->group.primary.index].edgeSwitches[nodep->group.primary.swIndex - 1].switchp = nodep;
            hfTop->edgeGroupList[nodep->group.primary.index].edgeSwitches[nodep->group.primary.swIndex - 1].swIdx = nodep->group.primary.swIndex;
            hfTop->edgeGroupList[nodep->group.primary.index].edgeSwitches[nodep->group.primary.swIndex - 1].swType = GROUP_BIT_SW_TYP_EDGE;
            hfTop->edgeGroupList[nodep->group.primary.index].edgeSwitches[nodep->group.primary.swIndex - 1].groupType = GROUP_TYPE_EDGE;
            hfTop->edgeGroupList[nodep->group.primary.index].edgeSwitches[nodep->group.primary.swIndex - 1].groupIndex = nodep->group.primary.index + 1;
            nodep->routingData = &hfTop->edgeGroupList[nodep->group.primary.index].edgeSwitches[nodep->group.primary.swIndex - 1];
            hfTop->edgeGroupList[nodep->group.primary.index].discoveryStatus = TRUE;
        } else if (nodep->personality == CP_TIER_TREE_CORE_SWITCH) {
            ASSERT((nodep->group.primary.index+1) > 0);
            ASSERT((nodep->group.primary.index+1) <= hfTop->maxEdgeGroups);
            ASSERT((nodep->group.primary.swIndex - (MAX_SWITCH_IN_GROUPS >> 1) + 1) > 0);
            ASSERT((nodep->group.primary.swIndex - (MAX_SWITCH_IN_GROUPS >> 1) + 1) <= hfTop->maxAggSwitchPerEdgeGroups);
            hfTop->edgeGroupList[nodep->group.primary.index].aggSwitches[nodep->group.primary.swIndex - (MAX_SWITCH_IN_GROUPS >> 1)].swIdx = 
                nodep->group.primary.swIndex - (MAX_SWITCH_IN_GROUPS >> 1) + 1;
            hfTop->edgeGroupList[nodep->group.primary.index].aggSwitches[nodep->group.primary.swIndex - (MAX_SWITCH_IN_GROUPS >> 1)].switchp = nodep;
            hfTop->edgeGroupList[nodep->group.primary.index].aggSwitches[nodep->group.primary.swIndex - (MAX_SWITCH_IN_GROUPS >> 1)].swType = GROUP_BIT_SW_TYP_AGG;
            hfTop->edgeGroupList[nodep->group.primary.index].aggSwitches[nodep->group.primary.swIndex - (MAX_SWITCH_IN_GROUPS >> 1)].groupType = GROUP_TYPE_EDGE;
            hfTop->edgeGroupList[nodep->group.primary.index].aggSwitches[nodep->group.primary.swIndex - (MAX_SWITCH_IN_GROUPS >> 1)].groupIndex = nodep->group.primary.index + 1;
            nodep->routingData = &hfTop->edgeGroupList[nodep->group.primary.index].aggSwitches[nodep->group.primary.swIndex - (MAX_SWITCH_IN_GROUPS >> 1)];
                hfTop->edgeGroupList[nodep->group.primary.index].discoveryStatus = TRUE;
        } else {
            IB_LOG_ERROR_FMT(__func__, "Unknown switch personality in 2 tier hierarchical fattree topology. Node: %s personality: %d", 
                sm_nodeDescString(nodep), nodep->personality);
            return VSTATUS_BAD;
        }
    } else if (topop->maxTier == 1) {
        if (nodep->personality == CP_TIER_TREE_EDGE_SWITCH) {
            ASSERT((nodep->group.primary.index+1) > 0);
            ASSERT((nodep->group.primary.index+1) <= hfTop->maxEdgeGroups);
            ASSERT(nodep->group.primary.swIndex > 0);
            ASSERT(nodep->group.primary.swIndex <= hfTop->maxEdgeSwitchPerEdgeGroups);
            hfTop->edgeGroupList[nodep->group.primary.index].edgeSwitches[nodep->group.primary.swIndex - 1].switchp = nodep;
            hfTop->edgeGroupList[nodep->group.primary.index].edgeSwitches[nodep->group.primary.swIndex - 1].swIdx = nodep->group.primary.swIndex;
            hfTop->edgeGroupList[nodep->group.primary.index].edgeSwitches[nodep->group.primary.swIndex - 1].swType = GROUP_BIT_SW_TYP_EDGE;
            hfTop->edgeGroupList[nodep->group.primary.index].edgeSwitches[nodep->group.primary.swIndex - 1].groupType = GROUP_TYPE_EDGE;
            hfTop->edgeGroupList[nodep->group.primary.index].edgeSwitches[nodep->group.primary.swIndex - 1].groupIndex = nodep->group.primary.index + 1;
            nodep->routingData = &hfTop->edgeGroupList[nodep->group.primary.index].edgeSwitches[nodep->group.primary.swIndex - 1];
                hfTop->edgeGroupList[nodep->group.primary.index].discoveryStatus = TRUE;
        } else {
            IB_LOG_ERROR_FMT(__func__, "Unknown switch personality in 1 tier hierarchical fattree topology. Node: %s personality: %d", 
                sm_nodeDescString(nodep), nodep->personality);
            return VSTATUS_BAD;
        }
    } else {
        IB_LOG_ERROR_FMT(__func__, "Unsupported maximum tier of %d in hierarchical fat tree topology", topop->maxTier);
        return VSTATUS_BAD;
    }
    if (sm_config.hierarchicalFTreeRouting.debug > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_MEDIUM) {
        FattreeSwitch_t * ftSwp = (FattreeSwitch_t *)nodep->routingData;
        if (ftSwp != NULL) {
            IB_LOG_INFINI_INFO_FMT(__func__, "Discovery of %s completed. Emplaced switch to ==>  "
                "group type: %d group index: %d switch type: %d switch index: %d", 
                sm_nodeDescString(nodep), ftSwp->groupType, ftSwp->groupIndex, ftSwp->swType, ftSwp->swIdx);
        }
    }

    IB_LOG_ERROR_FMT(__func__, "Returning from _discover_node with full setup");
    return VSTATUS_OK;
}


//******************************************************** VL mapping related functions ************************************************* */
static Status_t _init_scvl_maps(Qos_t * qos)
{
    int i;

    // Fat tree should only have situation of 0, so situations 1-3 are being marked as invalid/undefined
    for (i = 0; i < STL_MAX_SCS; i++) {
        SIT_SC2VLT sitScVlInvalid = {
            .s.SC = i,
            .s.VL = 15,
            .s.Reserved = 0 };
        qos->sitscvlt.SitSC2VLtMap[i].s.Sit1ScVl = sitScVlInvalid.AsReg16;
        qos->sitscvlt.SitSC2VLtMap[i].s.Sit2ScVl = sitScVlInvalid.AsReg16;
        qos->sitscvlt.SitSC2VLtMap[i].s.Sit3ScVl = sitScVlInvalid.AsReg16;
    }
}

//=================== Hierarchical fattree topology discovery related functions ends ========================================================

//******************************** URT Control related functions ************************************************************************* */

static Status_t _setup_xft(Topology_t * topop, Node_t * switchp, Node_t * nodep, Port_t * orig_portp, uint8_t * portnos)
{
    return VSTATUS_OK;
}

static int get_shift(int val)
{
    int shift = 0;
    while (val > 1) {
        val /= 2;
        shift++;
    }
    return shift;
}

static Status_t allocate_terminal_table_control(Topology_t * topop, Node_t * switchp, int numRows)
{
    Status_t status = VSTATUS_OK;
    HierarchicalFattreeTopology_t * ftTop = (HierarchicalFattreeTopology_t *)topop->routingModule->data;
    FattreeSwitch_t * ftSwp = (FattreeSwitch_t *)switchp->routingData;
    STL_HFT_DATA * hft;
    Select32_t tsel;

    if (!is_ft_switch_valid(ftSwp)) {
        IB_LOG_ERROR_FMT(__func__, "Incorrect switch information for node %s. Switch type %d switch index %d group type %d group index %d.", 
            sm_nodeDescString(switchp), ftSwp->swType, ftSwp->swIdx, ftSwp->groupType, ftSwp->groupIndex);
        return VSTATUS_BAD;
    }

    memset(&tsel, 0, sizeof(tsel));
    tsel.Mask = ftTop->hfiMask;

    status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *)&hft);
    if (status != VSTATUS_OK)
        return status;
    memset(hft, 0, sizeof(STL_HFT_DATA));

    hft->TableNum = TERMINAL_TABLE; // Terminal table is URT[2], if this changes, we will need to change HFT Selects as well
    hft->TableType = STL_HFT_TABLE_CONTROL_DATA;
    hft->next = switchp->hft[STL_HFT_TABLE_CONTROL_DATA];
    switchp->hft[STL_HFT_TABLE_CONTROL_DATA] = hft;
    StlSetAllPortsInPortMask(hft->Ports, switchp->nodeInfo.NumPorts);

    status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_TBL_CONTROL), &hft->Hft.HftPtr);
    if (status != VSTATUS_OK) {
        vs_pool_free(&sm_pool, (void *)hft);
        return status;
    }

    hft->Hft.TableControl->FDBEntrySize = FDB_ENTRY_1;
    hft->Hft.TableControl->TableSelect.DSelect1 = tsel;
    hft->Hft.TableControl->TableSelectAdaptive = hft->Hft.TableControl->TableSelect;
    hft->Hft.TableControl->OportSelect.DSelect1.Mask = 0;
    hft->Hft.TableControl->OportSelectAdaptive = hft->Hft.TableControl->OportSelect;

    // We need to make sure we are at the right group and switch at this point
    hft->Hft.TableControl->AtTargetMask = ftTop->groupTypeMask | ftTop->groupMask | ftTop->switchTypeMask | ftTop->switchMask;
    hft->Hft.TableControl->AtTargetCompare = (((ftSwp->groupType - 1) << ftTop->groupTypeShift) | (ftSwp->groupIndex << ftTop->groupShift)) 
                                                    | ((ftSwp->swType << ftTop->switchTypeShift) | (ftSwp->swIdx << ftTop->switchShift));
    return VSTATUS_OK;
}

static Status_t allocate_intra_group_table_control(Topology_t * topop, Node_t * switchp, int numRows)
{
    Status_t status = VSTATUS_OK;
    HierarchicalFattreeTopology_t * ftTop = (HierarchicalFattreeTopology_t *)topop->routingModule->data;
    FattreeSwitch_t * ftSwp = (FattreeSwitch_t *)switchp->routingData;
    STL_HFT_DATA * hft;

    status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *)&hft);
    if (status != VSTATUS_OK)
        return status;
    memset(hft, 0, sizeof(STL_HFT_DATA));

    hft->TableNum = INTRA_GROUP_TABLE; // Intra-group table is URT[1], if this changes, we will need to change HFT Selects as well
    hft->TableType = STL_HFT_TABLE_CONTROL_DATA;
    hft->next = switchp->hft[STL_HFT_TABLE_CONTROL_DATA];
    switchp->hft[STL_HFT_TABLE_CONTROL_DATA] = hft;
    StlSetAllPortsInPortMask(hft->Ports, switchp->nodeInfo.NumPorts);

    status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_TBL_CONTROL), &hft->Hft.HftPtr);
    if (status != VSTATUS_OK) {
        vs_pool_free(&sm_pool, (void *)hft);
        return status;
    }

    hft->Hft.TableControl->FDBEntrySize = FDB_ENTRY_NONE;
    hft->Hft.TableControl->TableSelect.DSelect1.Mask = ftTop->switchTypeMask | ftTop->switchMask;
    hft->Hft.TableControl->TableSelect.DSelect1.Shift = ftTop->switchShift - get_shift(numRows);
    if (topop->maxTier == 3 && ftSwp->groupType == GROUP_TYPE_CORE && ftSwp->swType == GROUP_BIT_SW_TYP_EDGE) {
        // We want the group type to be prepended to the value from part 1
        hft->Hft.TableControl->TableSelect.DSelect2.Mask = ftTop->groupTypeMask;
        hft->Hft.TableControl->TableSelect.DSelect2.Shift = ftTop->switchShift + HLID_GROUP_BITS_16B - 1 - get_shift(numRows);
    }
    hft->Hft.TableControl->TableSelect.HashRand.Mask = numRows - 1;
    hft->Hft.TableControl->TableSelectAdaptive = hft->Hft.TableControl->TableSelect;

    hft->Hft.TableControl->OportSelect.HashRand.Mask = 0xFFFFFFFFFFFFFFFF;
    hft->Hft.TableControl->OportSelectAdaptive = hft->Hft.TableControl->OportSelect;

    // We need to make sure we are at the right group at this point
    hft->Hft.TableControl->AtTargetMask = ftTop->groupTypeMask | ftTop->groupMask;
    hft->Hft.TableControl->AtTargetCompare = ((ftSwp->groupType - 1) << ftTop->groupTypeShift) | (ftSwp->groupIndex << ftTop->groupShift);
    return VSTATUS_OK;
}

static Status_t allocate_inter_group_table_control(Topology_t * topop, Node_t * switchp, int numRows)
{
    Status_t status = VSTATUS_OK;
    HierarchicalFattreeTopology_t * ftTop = (HierarchicalFattreeTopology_t *)topop->routingModule->data;
    FattreeSwitch_t * ftSwp = (FattreeSwitch_t *)switchp->routingData;
    STL_HFT_DATA * hft;

    status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *)&hft);
    if (status != VSTATUS_OK)
        return status;
    memset(hft, 0, sizeof(STL_HFT_DATA));

    hft->TableNum = INTER_GROUP_TABLE; // Inter-group table is URT[0], if this changes, we will need to change HFT Selects as well
    hft->TableType = STL_HFT_TABLE_CONTROL_DATA;
    hft->next = switchp->hft[STL_HFT_TABLE_CONTROL_DATA];
    switchp->hft[STL_HFT_TABLE_CONTROL_DATA] = hft;
    StlSetAllPortsInPortMask(hft->Ports, switchp->nodeInfo.NumPorts);

    status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_TBL_CONTROL), &hft->Hft.HftPtr);
    if (status != VSTATUS_OK) {
        vs_pool_free(&sm_pool, (void *)hft);
        return status;
    }

    hft->Hft.TableControl->FDBEntrySize = FDB_ENTRY_NONE;
    hft->Hft.TableControl->TableSelect.DSelect1.Mask = ftTop->groupTypeMask | ftTop->groupMask;
    hft->Hft.TableControl->TableSelect.DSelect1.Shift = ftTop->groupShift - get_shift(numRows);
    hft->Hft.TableControl->TableSelect.HashRand.Mask = numRows - 1;
    hft->Hft.TableControl->TableSelectAdaptive = hft->Hft.TableControl->TableSelect;

    hft->Hft.TableControl->OportSelect.HashRand.Mask = 0xFFFFFFFFFFFFFFFF;
    hft->Hft.TableControl->OportSelectAdaptive = hft->Hft.TableControl->OportSelect;

    if (topop->maxTier == 3 && ftSwp->groupType == GROUP_TYPE_CORE && ftSwp->swType == GROUP_BIT_SW_TYP_EDGE) {
        hft->Hft.TableControl->AtTargetMask = ftTop->groupTypeMask | ftTop->groupMask;
        hft->Hft.TableControl->AtTargetCompare = ((ftSwp->secondaryGroupType - 1) << ftTop->groupTypeShift) 
                                                | (ftSwp->secondaryGroupIndex << ftTop->groupShift);
    }
    return VSTATUS_OK;
}

static inline int get_oport_select(HFT_SELECT_DATA * sel, Topology_t * topop, Node_t * switchp)
{
    FattreeSwitch_t * ftSwp = (FattreeSwitch_t *)switchp->routingData;
    sel->AsReg32 = 0;
    sel->s.RC = FT_RC_ADAPTIVE;
    sel->s.VLLevel = FT_VL_BITS;
    if (topop->maxTier == 3 && ftSwp->groupType == GROUP_TYPE_CORE && ftSwp->swType == GROUP_BIT_SW_TYP_EDGE) {
        sel->s.AtTarget = FT_AT_GROUP_BIT | FT_AT_SW_BIT | FT_AT_EDGE_GROUP_BIT;
        return FT_SELECT_NUM + 2;
    }
    sel->s.AtTarget = FT_AT_GROUP_BIT | FT_AT_SW_BIT;

    return FT_SELECT_NUM;
}

static Status_t _get_hierarchical_selects(Topology_t * topop, Node_t * switchp, HFT_SELECT_DATA * oportSelectMask, 
    int * numEntries, STL_HFT_SELECT ** hftSelects)
{

    // NOTE: Will need updated when URTs 3,4, and 5 are being utilized. This will likely be done with a combination of XBit0 and Override
    //       This will then require an update to get_oport_select as well

    STL_HFT_SELECT * sel;

    *numEntries = get_oport_select(oportSelectMask, topop, switchp);

    if (vs_pool_alloc(&sm_pool, sizeof(STL_HFT_SELECT)  *(*numEntries), (void *)&sel) != VSTATUS_OK)
        return VSTATUS_BAD;

    memset(sel, 0, sizeof(STL_HFT_SELECT) *(*numEntries));
    *hftSelects = sel;
    uint8_t mask;
    FattreeSwitch_t * ftSwp = (FattreeSwitch_t *)switchp->routingData;
    if (topop->maxTier == 3 && ftSwp->groupType == GROUP_TYPE_CORE && ftSwp->swType == GROUP_BIT_SW_TYP_EDGE) {
        mask = FT_AT_GROUP_BIT | FT_AT_SW_BIT | FT_AT_EDGE_GROUP_BIT;
    } else {
        mask = FT_AT_GROUP_BIT | FT_AT_SW_BIT;
    }

    // Check if we're at switch, if so, use terminal table
    sel[0].Mask.s.AtTarget = mask;
    sel[0].Compare.s.AtTarget = FT_AT_GROUP_BIT | FT_AT_SW_BIT; // At Group and Switch
    sel[0].Action = HFT_SEL_1MIN_TBL2;       // URT[2] is the terminal table for tier 1 switches, which we should be at a tier 1 switch here                         

    // Deterministic Routing
    sel[1].Mask.s.RC = FT_RC_ADAPTIVE;
    sel[1].Mask.s.AtTarget = mask;
    sel[1].Compare.s.AtTarget = FT_AT_GROUP_BIT; // At group, not switch
    sel[1].Action = HFT_SEL_1MIN_TBL1;           // Use the intra-group table to navigate to the right switch

    sel[2].Mask.s.RC = FT_RC_ADAPTIVE;
    sel[2].Mask.s.AtTarget = mask;         // We are not at the group
    sel[2].Action = HFT_SEL_1MIN_TBL0;     // Use the iter-group table to navigate to the right group

    // Adaptive Routing
    sel[3].Mask.s.RC = FT_RC_ADAPTIVE;
    sel[3].Compare.s.RC = FT_RC_ADAPTIVE; // Actively using adaptive routing
    sel[3].Mask.s.AtTarget = mask;
    sel[3].Compare.s.AtTarget = FT_AT_GROUP_BIT; // At group, not switch
    sel[3].Action = HFT_SEL_2MIN_TBL1;

    sel[4].Mask.s.RC = FT_RC_ADAPTIVE;
    sel[4].Compare.s.RC = FT_RC_ADAPTIVE;                       // Actively using adaptive routing
    sel[4].Compare.s.AtTarget = FT_AT_GROUP_BIT | FT_AT_SW_BIT; // Not at group
    sel[4].Action = HFT_SEL_2MIN_TBL0;

    // Special cases for tier 2 of a 3 tier tree
    if (topop->maxTier == 3 && ftSwp->groupType == GROUP_TYPE_CORE && ftSwp->swType == GROUP_BIT_SW_TYP_EDGE) {
        sel[5].Mask.s.RC = FT_RC_ADAPTIVE;
        sel[5].Mask.s.AtTarget = mask;
        sel[5].Compare.s.AtTarget = FT_AT_EDGE_GROUP_BIT; // At group, not switch
        sel[5].Action = HFT_SEL_1MIN_TBL1;

        sel[6].Mask.s.RC = FT_RC_ADAPTIVE;
        sel[6].Compare.s.RC = FT_RC_ADAPTIVE;                       // Actively using adaptive routing
        sel[6].Mask.s.AtTarget = mask;
        sel[6].Compare.s.AtTarget = FT_AT_EDGE_GROUP_BIT;
        sel[6].Action = HFT_SEL_2MIN_TBL1;
    }

    return VSTATUS_OK;
}

static void init_hft_sc_mod_lut(HFT_SC_MOD_LUT * scModLutp)
{
    memset(scModLutp, 0, sizeof(HFT_SC_MOD_LUT));

    // LUT flag initial value is zero.  Switch ASIC will set the flag
    // when the situation occurs.

    scModLutp->s.SCModS00Ep00 = 0x00;	/* RW/-S--, GROUP: 0x0, sc_mod value when s=00 & ep_type=00	*/
    scModLutp->s.SCModS00Ep01 = 0x00;	/* RW/-S--, GROUP: 0x0, sc_mod value when s=00 & ep_type=01 	*/
    scModLutp->s.SCModS00Ep10 = 0x00;	/* RW/-S--, GROUP: 0x0, sc_mod value when s=00 & ep_type=10 	*/
    scModLutp->s.SCModS00Ep11 = 0x00;	/* RW/-S--, GROUP: 0x0, sc_mod value when s=00 & ep_type=11 	*/

    scModLutp->s.SCModS01Ep00 = 0x00;	/* RW/-S--, GROUP: 0x0, sc_mod value when s=01 & ep_type=00 	*/
    scModLutp->s.SCModS01Ep01 = 0x00;	/* RW/-S--, GROUP: 0x0, sc_mod value when s=01 & ep_type=01 	*/
    scModLutp->s.SCModS01Ep10 = 0x00;	/* RW/-S--, GROUP: 0x0, sc_mod value when s=01 & ep_type=10 	*/
    scModLutp->s.SCModS01Ep11 = 0x00;	/* RW/-S--, GROUP: 0x0, sc_mod value when s=01 & ep_type=11 	*/

    scModLutp->s.SCModS10Ep00 = 0x00;	/* RW/-S--, GROUP: 0x0, sc_mod value when s=10 & ep_type=00 	*/
    scModLutp->s.SCModS10Ep01 = 0x00;	/* RW/-S--, GROUP: 0x0, sc_mod value when s=10 & ep_type=01 	*/
    scModLutp->s.SCModS10Ep10 = 0x00;	/* RW/-S--, GROUP: 0x0, sc_mod value when s=10 & ep_type=10 	*/
    scModLutp->s.SCModS10Ep11 = 0x00;	/* RW/-S--, GROUP: 0x0, sc_mod value when s=10 & ep_type=11 	*/

    scModLutp->s.SCModS11Ep00 = 0x00;	/* RW/-S--, GROUP: 0x0, sc_mod value when s=11 & ep_type=00 	*/
    scModLutp->s.SCModS11Ep01 = 0x00;	/* RW/-S--, GROUP: 0x0, sc_mod value when s=11 & ep_type=01 	*/
    scModLutp->s.SCModS11Ep10 = 0x00;	/* RW/-S--, GROUP: 0x0, sc_mod value when s=11 & ep_type=10 	*/
    scModLutp->s.SCModS11Ep11 = 0x00;	/* RW/-S--, GROUP: 0x0, sc_mod value when s=11 & ep_type=11 	*/
}

static Status_t init_control_hft(Topology_t * topop, Node_t * switchp)
{
    STL_HFT_DATA * hft;
    Status_t s = VSTATUS_OK;

    if (switchp->hft[STL_HFT_CONTROL_DATA]) {
        return VSTATUS_OK;
    }

    s = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *)&hft);
    if (s != VSTATUS_OK) return s;
    memset(hft, 0, sizeof(STL_HFT_DATA));

    hft->TableType = STL_HFT_CONTROL_DATA;

    // Applies to all ports
    StlSetAllPortsInPortMask(hft->Ports, switchp->nodeInfo.NumPorts);

    s = vs_pool_alloc(&sm_pool, sizeof(STL_HIERARCHICAL_CONTROL), &hft->Hft.HftPtr);
    if (s != VSTATUS_OK) {
        vs_pool_free(&sm_pool, (void *)hft);
        return s;
    }

    hft->next = switchp->hft[STL_HFT_CONTROL_DATA];
    switchp->hft[STL_HFT_CONTROL_DATA] = hft;

    memset(hft->Hft.HftPtr, 0, sizeof(STL_HIERARCHICAL_CONTROL));

    hft->Hft.Control->SelectTop = get_oport_select(&hft->Hft.Control->OportSelectMask, topop, switchp) - 1;
    hft->Hft.Control->s.IsOverrideEnabled = topop->routingModule->funcs.override_in_use();

    // Initialize URT type (u_type) fields and enable any LUT flag
    // to drop packets that produced the flag.
    hft->Hft.Control->URTTypes.s.UtypeUrt0 = 0;
    hft->Hft.Control->URTTypes.s.UtypeUrt1 = 0;
    hft->Hft.Control->URTTypes.s.UtypeUrt2 = 0;
    hft->Hft.Control->URTTypes.s.UtypeUrt3 = 0;
    hft->Hft.Control->URTTypes.s.UtypeUrt4 = 0;
    hft->Hft.Control->URTTypes.s.UtypeUrt5 = 0;
    hft->Hft.Control->URTTypes.s.LutflagPktdropEn = 0;

    // Initialize SC MOD LUTs
    init_hft_sc_mod_lut(&hft->Hft.Control->SCModLUT.SCMod0Lut);
    init_hft_sc_mod_lut(&hft->Hft.Control->SCModLUT.SCMod1Lut);
    init_hft_sc_mod_lut(&hft->Hft.Control->SCModLUT.SCMod2Lut);
    init_hft_sc_mod_lut(&hft->Hft.Control->SCModLUT.SCMod3Lut);

    return VSTATUS_OK;
}

static Status_t generate_control_tables(Topology_t * topop, HierarchicalFattreeTopology_t * hfTop, Node_t * switchp)
{
    Status_t status = VSTATUS_OK;
    if (!topology_passcount || !bitset_test(&old_switchesInUse, switchp->swIdx)) {
        status = init_control_hft(topop, switchp);
        status = init_hft_selects(topop, switchp);
    }
    return status;
}


//********************HFT generation related functions starts **********************************************************************

static int get_num_rows_min(int totalRows, int val)
{
    val = ports_used(val);
    int i, numRows = val / OPORTS_PER_FDB_ENTRY;
    if (val % OPORTS_PER_FDB_ENTRY)
        numRows++;

    if (numRows > totalRows)
        return totalRows;

    // must be a power of 2
    i = 0;
    while (numRows > (1 << i)) {
        i++;
    }
    return (1 << i);
}

static int get_entries_per_row(int portCount, int numRows)
{
    portCount = ports_used(portCount);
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

    // For a maximum of up to 4 rows per switch.
    if (!(portCount % 4)) {
        if ((portCount / 4) <= OPORTS_PER_FDB_ENTRY) {
            return portCount / 4;
        }
    }

    return 0;
}

static void shuffle_ports(int * ports, size_t n)
{
    if (n > 2 && n != 4) {
        size_t i;
        for (i = 0; i < (n - 1); i++) {
            size_t j = i + rand() / (RAND_MAX / (n - i) + 1);
            unsigned int t = ports[j];
            ports[j] = ports[i];
            ports[i] = t;
        }
    }
}

static void dump_HFT_to_file(Node_t * switchp, STL_HFT_DATA * hft, char * fileName)
{
    char buf[4096];
    FormatStlPortMask(buf, hft->Ports, switchp->nodeInfo.NumPorts + 1, 4096);
    FILE * local_file;

    if ((local_file = fopen(fileName, "a+"))) {
        fprintf(local_file, "Device Info-%s\n", sm_nodeDescString(switchp));
        fprintf(local_file, "Table %d\n", hft->TableNum);
        fprintf(local_file, "%s\n", buf);
        debug_print_hft(local_file, hft);
        fprintf(local_file, "\n", buf);
        fclose(local_file);
    } else {
        IB_LOG_ERROR_FMT(__func__, "Failed to open HFT dump table file %s for switch %s", fileName, sm_nodeDescString(switchp));
    }
}

static void fill_HFT_entries(int startAddress, int maxRowsPerSwitch, int entriesPerRow, int * ports, int portCount, STL_HFT_DATA * hft)
{
    int nextPort = 0;
    int address, entry;
    int i;
    portCount = ports_used(portCount);
    if (portCount <= 0)
        return;
    for (address = startAddress; address < startAddress + maxRowsPerSwitch; address++) {
        for (entry = 0; entry < (entriesPerRow ? entriesPerRow : OPORTS_PER_FDB_ENTRY); entry++) {
            if (!entriesPerRow && nextPort == 0) {
                shuffle_ports(ports, portCount);
            }
            hft->Hft.Routes[(address  * OPORTS_PER_FDB_ENTRY) / OPORTS_PER_BLOCK].Oports[(address  * OPORTS_PER_FDB_ENTRY + entry) % OPORTS_PER_BLOCK].s.PortNum = ports[nextPort];
            nextPort++;
            if (nextPort == portCount)
                nextPort = 0;
        }
    }
}

static STL_HFT_DATA * initialize_HFT_for_route_data(Node_t * switchp, int totalNodes, int rowsPerNode, int fdbEntrySize, HierarchicalFatTreeTableType tblType)
{
    Status_t status = VSTATUS_OK;
    STL_HFT_DATA * hft;
    int numRows = rowsPerNode  * totalNodes;
    if (rowsPerNode > OPORTS_PER_FDB_ENTRY) {
        // If > OPORTS_PER_FDB_ENTRY rows are required complex logic is required for distributing oports over the URT rows.
        // MYR switch has at most 96 ports, implies more than 64 ports to any DLID is not necessary in fat tree. 
        // Hence rowsPerNode>OPORTS_PER_FDB_ENTRY is not required.
        IB_LOG_ERROR_FMT(__func__, "Node-%s, table Num-%d. max URT rows per node (%d) is greater than OPORTS_PER_FDB_ENTRY (%d)", 
            sm_nodeDescString(switchp), tblType, rowsPerNode, OPORTS_PER_FDB_ENTRY);
        return NULL;
    }
    if (numRows > switchp->switchInfo.HierarchicalFDBCap / OPORTS_PER_FDB_ENTRY) {
        IB_LOG_ERROR_FMT(__func__, "Node-%s, table Num-%d. totalNodes-%d. Total URT Rows required-%d is more than URT row capacity of %d rows.",
                         sm_nodeDescString(switchp), tblType, totalNodes, numRows, switchp->switchInfo.HierarchicalFDBCap / OPORTS_PER_FDB_ENTRY);
        return NULL;
    }
    // Allocate memory and configure HFT properties
    status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *)&hft);
    if (status != VSTATUS_OK) {
        IB_LOG_ERROR_FMT(__func__, "Node-%s, table Num-%d. Failed to allocate memory for STL_HFT_DATA", 
            sm_nodeDescString(switchp), INTER_GROUP_TABLE);
        return NULL;
    }

    memset(hft, 0, sizeof(STL_HFT_DATA));
    hft->TableType = STL_HFT_ROUTE_DATA;
    hft->TableNum = tblType;
    hft->TableSize = STL_HFT_BLOCKS(numRows  * OPORTS_PER_FDB_ENTRY, OPORTS_PER_BLOCK)  * OPORTS_PER_BLOCK;
    hft->EntrySize = fdbEntrySize;

    status = vs_pool_alloc(&sm_pool, hft->TableSize, (void *)&hft->Hft.HftPtr);
    if (status != VSTATUS_OK) {
        IB_LOG_ERROR_FMT(__func__, "Node-%s, table Num-%d. Failed to allocate memory for table,", sm_nodeDescString(switchp), tblType);
        return NULL;
    }
    hft->next = switchp->hft[STL_HFT_ROUTE_DATA];
    switchp->hft[STL_HFT_ROUTE_DATA] = hft;
    memset(hft->Hft.Routes, 0x7f, hft->TableSize);
    if (sm_config.hierarchicalFTreeRouting.debug > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_MEDIUM) {
        IB_LOG_INFINI_INFO_FMT(__func__, "HFT initialized for Switch-%s tableNum-%d. Total Nodes-%d, "
            "required row per node-%d total row required-%d", sm_nodeDescString(switchp), 
            tblType, totalNodes, rowsPerNode, numRows);
    }
    return hft;
}

Status_t get_HFIWise_port_group(Topology_t * topop, HierarchicalFattreeTopology_t * hfTop, 
    FattreeSwitch_t * ftSwp, PerHFIPortGroup_t * hfiwisePGP)
{
    int p;
    if (!ftSwp->switchp) {
        IB_LOG_ERROR_FMT(__func__, "Switch pointer is null");
        return VSTATUS_BAD;
    }
    if (!ftSwp->switchp->processorDownLinks) {
        if (sm_config.hierarchicalFTreeRouting.debug > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_LOW) {
            IB_LOG_INFINI_INFO_FMT(__func__, "Node %s processor downlinks are null", sm_nodeDescString(ftSwp->switchp));
        }
        return VSTATUS_OK;
    }
    if ((!ftSwp->switchp->processorDownLinks) || (!&ftSwp->switchp->downLinks)) {
        if (sm_config.hierarchicalFTreeRouting.debug > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_LOW) {
            IB_LOG_INFINI_INFO_FMT(__func__, "Node %s downlinks are null", sm_nodeDescString(ftSwp->switchp));
        }
        return VSTATUS_OK;
    }
    // HFIs are already attached to ftSwp->downLinks in the discovery phase
    for (p = bitset_find_first_one(&ftSwp->switchp->downLinks); p > 0; p = bitset_find_next_one(&ftSwp->switchp->downLinks, p + 1)) {
        Port_t * pPort = sm_find_port(topop, ftSwp->switchp->index, p);
        if (!sm_valid_port(pPort) || pPort->state <= IB_PORT_DOWN)
            continue;
        if (pPort != NULL) {
            Port_t * neighbor_portp = sm_find_port(topop, pPort->nodeno, pPort->portno);
            if (!sm_valid_port(neighbor_portp))
                continue;
            int hfiIndex = neighbor_portp->portData->lid & hfTop->hfiMask;
            if ((hfiIndex < 0) || (hfiIndex >= MAX_HFIS))
                continue;
            Node_t * neighbor = sm_find_node(topop, pPort->nodeno);
            if ((neighbor) && (neighbor->nodeInfo.NodeType != NI_TYPE_CA))
                continue;
            hfiwisePGP->hfiwisePorts[hfiIndex][hfiwisePGP->hfiwisePortcount[hfiIndex]++] = p;
            if (hfiwisePGP->hfiwisePortcount[hfiIndex] > hfiwisePGP->maxPortCount) {
                hfiwisePGP->maxPortCount = hfiwisePGP->hfiwisePortcount[hfiIndex];
            }
        }
    }
    return VSTATUS_OK;
}

static Status_t generate_terminal_table(Topology_t * topop, HierarchicalFattreeTopology_t * hfTop, Node_t * switchp)
{
    if (sm_config.hierarchicalFTreeRouting.debug > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_MEDIUM) {
        IB_LOG_INFINI_INFO_FMT(__func__, "Terminal URT generation started for %s", sm_nodeDescString(switchp));
    }
    FattreeSwitch_t * ftSwp = (FattreeSwitch_t *)switchp->routingData;
    Status_t status = VSTATUS_OK;
    STL_HFT_DATA * hft;
    int i, p;

    // determine minimal number of rows for terminal ports and cport.
    PerHFIPortGroup_t hfiwisePG = { .maxPortCount = 0, .hfiwisePorts = {0}, .hfiwisePortcount = {0} };
    status = get_HFIWise_port_group(topop, hfTop, ftSwp, &hfiwisePG);
    if (status != VSTATUS_OK) {
        IB_LOG_ERROR_FMT(__func__, "Failed to get HFI wise port group for switch %s", sm_nodeDescString(switchp));
        return status;
    }
    int maxRowsPerHFI = get_num_rows_min(switchp->switchInfo.HierarchicalFDBCap / OPORTS_PER_FDB_ENTRY, hfiwisePG.maxPortCount);
    hft = initialize_HFT_for_route_data(switchp, MAX_HFIS, maxRowsPerHFI, FDB_ENTRY_1, TERMINAL_TABLE);
    if (hft == NULL) {
        IB_LOG_ERROR_FMT(__func__, "Failed to initialize HFT route data for TERMINAL_TABLE table of switch-%s", sm_nodeDescString(switchp));
        return status;
    }
    // Same URT content is applicable for all ports
    for (p = bitset_find_first_one(&ftSwp->switchp->downLinks); p >= 0; p = bitset_find_next_one(&ftSwp->switchp->downLinks, p + 1)) {
        StlAddPortToPortMask(hft->Ports, p);
    }
    for (p = bitset_find_first_one(&ftSwp->switchp->upLinks); p >= 0; p = bitset_find_next_one(&ftSwp->switchp->upLinks, p + 1)) {
        StlAddPortToPortMask(hft->Ports, p);
    }
    StlAddPortToPortMask(hft->Ports, 0);
    // Setup control table
    status = generate_control_tables(topop, hfTop, switchp);
    if (status != VSTATUS_OK) {
        IB_LOG_ERROR_FMT(__func__, "Failed to generate control tables for switch %s", sm_nodeDescString(switchp));
        return status;
    }
    status = allocate_terminal_table_control(topop, switchp, maxRowsPerHFI);
    if (status != VSTATUS_OK) {
        IB_LOG_ERROR_FMT(__func__, "Failed to allocate Terminal table control CSR for switch %s", sm_nodeDescString(switchp));
        return status;
    }

    // Generate the terminal table contents
    hft->Hft.Routes[0].Oports[FDB_ENTRY_1 - 1].s.PortNum = 0; //Entry for cport of the switch itself
    for (i = 0; i < MAX_HFIS; i++) {
        if (hfiwisePG.hfiwisePortcount[i] > 0) {
            int startAddress = i  * maxRowsPerHFI;
            int entriesPerRow = get_entries_per_row(hfiwisePG.hfiwisePortcount[i], maxRowsPerHFI);
            fill_HFT_entries(startAddress, maxRowsPerHFI, entriesPerRow, hfiwisePG.hfiwisePorts[i], hfiwisePG.hfiwisePortcount[i], hft);
        }
    }

    //--------------------------------------- DUMP HFT--------------------------------------------------------
    if (sm_config.hierarchicalFTreeRouting.debug > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_MEDIUM) {
        dump_HFT_to_file(switchp, hft, HFT_DUMP_FILE_PATH);
        IB_LOG_INFINI_INFO_FMT(__func__, "Terminal URT generation completed for %s", sm_nodeDescString(switchp));
    }
    return VSTATUS_OK;
}

Status_t get_intra_group_switchwise_port_group(Topology_t * topop, HierarchicalFattreeTopology_t * hfTop, 
    FattreeSwitch_t * ftSwp, PerIntraGroupSwitchPortGroup_t * switchwisePGP, boolean checkUpLinks, 
    boolean checkDownLinks, FattreeSwitch_t * destFtSwp)
{
    int p;
    if (!ftSwp || !destFtSwp)
        return VSTATUS_BAD;
    if (!ftSwp->switchp || !destFtSwp->switchp)
        return VSTATUS_BAD;
    if (ftSwp->switchp->index == destFtSwp->switchp->index)
        return VSTATUS_OK;
    int switchIdx = (((destFtSwp->swType) << hfTop->switchTypeShift) | ((destFtSwp->swIdx) << hfTop->switchShift)) >> hfTop->bitForHFIs;
    int maxPorts = MAX_ROWS_PER_ENTRY * OPORTS_PER_FDB_ENTRY;
    if (sm_config.hierarchicalFTreeRouting.debug > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_MEDIUM) {
        IB_LOG_INFINI_INFO_FMT(__func__, " Started for %s and %s", sm_nodeDescString(ftSwp->switchp), sm_nodeDescString(destFtSwp->switchp));
    }
    if (checkUpLinks) {
        for (p = bitset_find_first_one(&ftSwp->switchp->upLinks); p > 0; p = bitset_find_next_one(&ftSwp->switchp->upLinks, p + 1)) {
            if (is_port_valid_for_dest(topop, ftSwp->switchp, p, destFtSwp->switchp)) {
                switchwisePGP->switchwisePorts[switchIdx][switchwisePGP->switchwisePortcount[switchIdx]++] = p;
                if (switchwisePGP->switchwisePortcount[switchIdx] > switchwisePGP->maxPortCount) {
                    switchwisePGP->maxPortCount = switchwisePGP->switchwisePortcount[switchIdx];
                }
            }
        }
    }

    if (checkDownLinks) {
        for (p = bitset_find_first_one(&ftSwp->switchp->downLinks); p > 0; p = bitset_find_next_one(&ftSwp->switchp->downLinks, p + 1)) {
            if (is_port_valid_for_dest(topop, ftSwp->switchp, p, destFtSwp->switchp)) {
                switchwisePGP->switchwisePorts[switchIdx][switchwisePGP->switchwisePortcount[switchIdx]++] = p;
                if (switchwisePGP->switchwisePortcount[switchIdx] > switchwisePGP->maxPortCount) {
                    switchwisePGP->maxPortCount = switchwisePGP->switchwisePortcount[switchIdx];
                }
            }
        }
    }
    if (sm_config.hierarchicalFTreeRouting.debug > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_MEDIUM) {
        if (switchwisePGP->switchwisePortcount[switchIdx]<=0) {
            IB_LOG_INFINI_INFO_FMT(__func__, "No valid ports found for route %s to %s", sm_nodeDescString(ftSwp->switchp), sm_nodeDescString(destFtSwp->switchp));
        }
    }
    return VSTATUS_OK;
}

static Status_t generate_edge_group_edge_switch_intra_group_table(Topology_t * topop, HierarchicalFattreeTopology_t * hfTop, Group_t * ftGroup, Node_t * switchp)
{
    if (sm_config.hierarchicalFTreeRouting.debug > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_MEDIUM) {
        IB_LOG_INFINI_INFO_FMT(__func__, "Intra group URT generation started for %s", sm_nodeDescString(switchp));
    }
    if (!switchp || !switchp->routingData)
        return VSTATUS_BAD;
    FattreeSwitch_t * ftSwp = (FattreeSwitch_t *)switchp->routingData;
    Status_t status = VSTATUS_OK;
    STL_HFT_DATA * hft;
    int p, i;
    ftSwp->intraGroupPortGroup = (PerIntraGroupSwitchPortGroup_t){ .maxPortCount = 0, .switchwisePortcount = {0}, .switchwisePorts = {0} };
    int selfSwitchIdx = (((ftSwp->swType) << hfTop->switchTypeShift) | ((ftSwp->swIdx) << hfTop->switchShift)) >> hfTop->bitForHFIs;
    for (i = 0; i < ftGroup->totalEdgeSwitch; i++) {
        int edgeSwitchIdx = (((ftGroup->edgeSwitches[i].swType) << hfTop->switchTypeShift) | 
            ((ftGroup->edgeSwitches[i].swIdx) << hfTop->switchShift)) >> hfTop->bitForHFIs;
        if (edgeSwitchIdx == selfSwitchIdx)
            continue;
        status = get_intra_group_switchwise_port_group(topop, hfTop, ftSwp, &ftSwp->intraGroupPortGroup, TRUE, FALSE, &ftGroup->edgeSwitches[i]);
        if (status != VSTATUS_OK) {
            IB_LOG_ERROR_FMT(__func__, "Failed to compute intra group switch wise port group for switch %s", sm_nodeDescString(switchp));
        }
    }
    int maxRowsPerIntraGroupSwitch = get_num_rows_min(switchp->switchInfo.HierarchicalFDBCap / OPORTS_PER_FDB_ENTRY, 
        ftSwp->intraGroupPortGroup.maxPortCount);
    hft = initialize_HFT_for_route_data(switchp, MAX_SWITCH_IN_GROUPS, maxRowsPerIntraGroupSwitch, FDB_ENTRY_8, INTRA_GROUP_TABLE);
    if (hft == NULL) {
        IB_LOG_ERROR_FMT(__func__, "Failed to initialize HFT route data for INTRA_GROUP_TABLE table of switch-%s", sm_nodeDescString(switchp));
        return status;
    }
    // Only packets from the ports connected to HFIs and the cport are handled through intra group table in normal case, faulty case
    // may have packets from ports connected to other switches.
    for (p = bitset_find_first_one(&ftSwp->switchp->downLinks); p >= 0; p = bitset_find_next_one(&ftSwp->switchp->downLinks, p + 1)) {
        StlAddPortToPortMask(hft->Ports, p);
    }
    for (p = bitset_find_first_one(&ftSwp->switchp->upLinks); p >= 0; p = bitset_find_next_one(&ftSwp->switchp->upLinks, p + 1)) {
        StlAddPortToPortMask(hft->Ports, p);
    }
    StlAddPortToPortMask(hft->Ports, 0);
    // Setup control table
    status = generate_control_tables(topop, hfTop, switchp);
    if (status != VSTATUS_OK) {
        IB_LOG_ERROR_FMT(__func__, "Failed to generate control tables for switch %s", sm_nodeDescString(switchp));
        return status;
    }
    status = allocate_intra_group_table_control(topop, switchp, maxRowsPerIntraGroupSwitch);
    if (status != VSTATUS_OK) {
        IB_LOG_ERROR_FMT(__func__, "Failed to allocateIntraGroupTableControl for switch %s", sm_nodeDescString(switchp));
        return status;
    }
    // Generate the Intragroup URT entries
    for (i = 0; i < ftGroup->totalEdgeSwitch; i++) {
        int edgeSwitchIdx = (((ftGroup->edgeSwitches[i].swType) << hfTop->switchTypeShift) | 
            ((ftGroup->edgeSwitches[i].swIdx) << hfTop->switchShift)) >> hfTop->bitForHFIs;
        if (edgeSwitchIdx == selfSwitchIdx)
            continue;
        if ((ftSwp->intraGroupPortGroup.switchwisePortcount[edgeSwitchIdx] <= 0))
                continue;
        int startAddress = edgeSwitchIdx  * maxRowsPerIntraGroupSwitch;
        int entriesPerRow = get_entries_per_row(ftSwp->intraGroupPortGroup.switchwisePortcount[edgeSwitchIdx], maxRowsPerIntraGroupSwitch);
        fill_HFT_entries(startAddress, maxRowsPerIntraGroupSwitch, entriesPerRow, ftSwp->intraGroupPortGroup.switchwisePorts[edgeSwitchIdx], 
            ftSwp->intraGroupPortGroup.switchwisePortcount[edgeSwitchIdx], hft);
    }
    // Path to the tier 2 switches in the same edge group are required only for tier 2 hierarchical fat tree. 
    // However in tier 3 hierarchical fattree it's not required. 
    // Because the agg switches are part of core groups for tier 3 hierarchical fat tree topologies
    if (topop->maxTier == 2) {
        for (i = 0; i < ftGroup->totalAggSwitch; i++) {
            int aggSwitchIdx = (((ftGroup->aggSwitches[i].swType) << hfTop->switchTypeShift) | 
                ((ftGroup->aggSwitches[i].swIdx) << hfTop->switchShift)) >> hfTop->bitForHFIs;
            status = get_intra_group_switchwise_port_group(topop, hfTop, ftSwp, &ftSwp->intraGroupPortGroup, TRUE, FALSE, &ftGroup->aggSwitches[i]);
            if (status != VSTATUS_OK) {
                IB_LOG_ERROR_FMT(__func__, "Failed to compute intra group switch wise port group for switch %s", sm_nodeDescString(switchp));
            }
            if ((ftSwp->intraGroupPortGroup.switchwisePortcount[aggSwitchIdx] <= 0) || (aggSwitchIdx == selfSwitchIdx))
                continue;
            int startAddress = (aggSwitchIdx  * maxRowsPerIntraGroupSwitch);
            int entriesPerRow = get_entries_per_row(ftSwp->intraGroupPortGroup.switchwisePortcount[aggSwitchIdx], maxRowsPerIntraGroupSwitch);
            fill_HFT_entries(startAddress, maxRowsPerIntraGroupSwitch, entriesPerRow, 
                ftSwp->intraGroupPortGroup.switchwisePorts[aggSwitchIdx], ftSwp->intraGroupPortGroup.switchwisePortcount[aggSwitchIdx], hft);
        }
    }
    // DUMP HFT
    if (sm_config.hierarchicalFTreeRouting.debug > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_MEDIUM) {
        dump_HFT_to_file(switchp, hft, HFT_DUMP_FILE_PATH);
        IB_LOG_INFINI_INFO_FMT(__func__, "Intra group URT generation for %s completed", sm_nodeDescString(switchp));
    }

    return status;
}

int get_edge_group_edge_switch_ports_for_core_group(Topology_t * topop, Group_t* destCoreGroup, FattreeSwitch_t * ftSwp, int * ports)
{
    int maxPortCount = 0;
    int p;
    if (!ftSwp->switchp)
        return maxPortCount;
    for (p = bitset_find_first_one(&ftSwp->switchp->upLinks); p > 0; p = bitset_find_next_one(&ftSwp->switchp->upLinks, p + 1)) {
        if (is_port_valid_for_group_to_core(topop, ftSwp->switchp, p, destCoreGroup, TRUE, TRUE)) {
            ports[maxPortCount++] = p;
        }
    }
    return maxPortCount;
}

Status_t get_group_wise_port_group(Topology_t * topop, HierarchicalFattreeTopology_t * hfTop, FattreeSwitch_t * ftSwp, PerGroupPortGroup_t * groupwisePGP,
    boolean checkUpLinks, boolean checkDownLinks)
{
    int p, i;
    if (!ftSwp->switchp)
        return VSTATUS_BAD;
    boolean checkEGAggs = topop->maxTier == 2;

    for (i = 0; i < hfTop->maxEdgeGroups; i++) {
        if ((ftSwp->groupType == GROUP_TYPE_EDGE && ftSwp->groupIndex == hfTop->edgeGroupList[i].groupIndex)
             || (ftSwp->secondaryGroupType == GROUP_TYPE_EDGE && ftSwp->secondaryGroupIndex == hfTop->edgeGroupList[i].groupIndex)) {
            continue;
        }
        int grpIdx = (((hfTop->edgeGroupList[i].groupType - 1) << hfTop->groupTypeShift) | 
            ((hfTop->edgeGroupList[i].groupIndex) << hfTop->groupShift)) >> hfTop->groupShift;
        if (checkDownLinks) {
            for (p = bitset_find_first_one(&ftSwp->switchp->downLinks); p > 0; p = bitset_find_next_one(&ftSwp->switchp->downLinks, p + 1)) {
                if (is_port_valid_for_group(topop, ftSwp->switchp, p, &hfTop->edgeGroupList[i], checkEGAggs, TRUE)) {
                    groupwisePGP->groupwisePorts[grpIdx][groupwisePGP->groupwisePortcount[grpIdx]++] = p;
                    if (groupwisePGP->groupwisePortcount[grpIdx] > groupwisePGP->maxPortCount) {
                        groupwisePGP->maxPortCount = groupwisePGP->groupwisePortcount[grpIdx];
                    }
                }
            }
        }
        if (checkUpLinks) {
            for (p = bitset_find_first_one(&ftSwp->switchp->upLinks); p > 0; p = bitset_find_next_one(&ftSwp->switchp->upLinks, p + 1)) {
                if (is_port_valid_for_group(topop, ftSwp->switchp, p, &hfTop->edgeGroupList[i], checkEGAggs, TRUE)) {
                    groupwisePGP->groupwisePorts[grpIdx][groupwisePGP->groupwisePortcount[grpIdx]++] = p;
                    if (groupwisePGP->groupwisePortcount[grpIdx] > groupwisePGP->maxPortCount) {
                        groupwisePGP->maxPortCount = groupwisePGP->groupwisePortcount[grpIdx];
                    }
                }
            }
        }
    }

    for (i = 0; i < hfTop->maxCoreGroups; i++) {
        if ((ftSwp->groupType == GROUP_TYPE_CORE && ftSwp->groupIndex == hfTop->coreGroupList[i].groupIndex)
             || (ftSwp->secondaryGroupType == GROUP_TYPE_CORE && ftSwp->secondaryGroupIndex == hfTop->coreGroupList[i].groupIndex)) {
            continue;
        }
        int grpIdx = ((((hfTop->coreGroupList[i].groupType - 1) << hfTop->groupTypeShift) | 
            ((hfTop->coreGroupList[i].groupIndex) << hfTop->groupShift)) >> hfTop->groupShift);
        if (checkDownLinks) {
            for (p = bitset_find_first_one(&ftSwp->switchp->downLinks); p > 0; p = bitset_find_next_one(&ftSwp->switchp->downLinks, p + 1)) {
                if (is_port_valid_for_group_to_core(topop, ftSwp->switchp, p, &hfTop->coreGroupList[i], TRUE, TRUE)) {
                    groupwisePGP->groupwisePorts[grpIdx][groupwisePGP->groupwisePortcount[grpIdx]++] = p;
                    if (groupwisePGP->groupwisePortcount[grpIdx] > groupwisePGP->maxPortCount) {
                        groupwisePGP->maxPortCount = groupwisePGP->groupwisePortcount[grpIdx];
                    }
                }
            }
        }
        if (checkUpLinks) {
            for (p = bitset_find_first_one(&ftSwp->switchp->upLinks); p > 0; p = bitset_find_next_one(&ftSwp->switchp->upLinks, p + 1)) {
                if (is_port_valid_for_group_to_core(topop, ftSwp->switchp, p, &hfTop->coreGroupList[i], TRUE, TRUE)) {
                    groupwisePGP->groupwisePorts[grpIdx][groupwisePGP->groupwisePortcount[grpIdx]++] = p;
                    if (groupwisePGP->groupwisePortcount[grpIdx] > groupwisePGP->maxPortCount) {
                        groupwisePGP->maxPortCount = groupwisePGP->groupwisePortcount[grpIdx];
                    }
                }
            }
        }
    }
    return VSTATUS_OK;
}

static Status_t generate_edge_group_edge_switch_inter_group_table(Topology_t * topop, HierarchicalFattreeTopology_t * hfTop, Group_t * ftGroup, Node_t * switchp)
{
    if (!switchp) {
        return VSTATUS_BAD;
    }
    if (!switchp->routingData) {
        IB_LOG_ERROR_FMT(__func__, "Routing data is not available for switch %s", sm_nodeDescString(switchp));
        return VSTATUS_BAD;
    }
    if (sm_config.hierarchicalFTreeRouting.debug > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_MEDIUM) {
        IB_LOG_INFINI_INFO_FMT(__func__, "Inter group URT generation started for %s", sm_nodeDescString(switchp));
    }
    FattreeSwitch_t * ftSwp = (FattreeSwitch_t *)switchp->routingData;
    Status_t status = VSTATUS_OK;
    STL_HFT_DATA * hft;
    int p, i, groupIndex;
    ftSwp->interGroupPortGroup = (PerGroupPortGroup_t){ .maxPortCount = 0, .groupwisePorts = {0}, .groupwisePortcount = {0} };
    get_group_wise_port_group(topop, hfTop, ftSwp, &ftSwp->interGroupPortGroup, TRUE, FALSE);
    int maxRowsPerGroup = get_num_rows_min(switchp->switchInfo.HierarchicalFDBCap / OPORTS_PER_FDB_ENTRY, ftSwp->interGroupPortGroup.maxPortCount);
    hft = initialize_HFT_for_route_data(switchp, MAX_GROUPS, maxRowsPerGroup, FDB_ENTRY_8, INTER_GROUP_TABLE);
    if (hft == NULL) {
        IB_LOG_ERROR_FMT(__func__, "Failed to initialize HFT route data for INTER_GROUP_TABLE table of switch-%s", 
            sm_nodeDescString(switchp));
        return status;
    }

    // Only packets from the ports connected to HFIs and the cport are handled through intra group table.
    for (i = 0, p = bitset_find_first_one(&ftSwp->switchp->downLinks); p >= 0; 
        p = bitset_find_next_one(&ftSwp->switchp->downLinks, p + 1)) {
        StlAddPortToPortMask(hft->Ports, p);
    }
    for (i = 0, p = bitset_find_first_one(&ftSwp->switchp->upLinks); p >= 0; 
        p = bitset_find_next_one(&ftSwp->switchp->upLinks, p + 1)) {
        StlAddPortToPortMask(hft->Ports, p);
    }
    StlAddPortToPortMask(hft->Ports, 0);
    // Setup control table
    status = generate_control_tables(topop, hfTop, switchp);
    if (status != VSTATUS_OK) {
        IB_LOG_ERROR_FMT(__func__, "Failed to generate control tables for switch %s", 
            sm_nodeDescString(switchp));
        return status;
    }
    status = allocate_inter_group_table_control(topop, switchp, maxRowsPerGroup);
    if (status != VSTATUS_OK) {
        IB_LOG_ERROR_FMT(__func__, "Failed to allocate Inter Group Table Control for switch %s", 
            sm_nodeDescString(switchp));
        return status;
    }
    // Generate the Intergroup URT entries
    for (groupIndex = 0; groupIndex < hfTop->maxEdgeGroups; groupIndex++) {
        int edgeGroupIdx = ((((hfTop->edgeGroupList[groupIndex].groupType - 1) << hfTop->groupTypeShift) | 
            (hfTop->edgeGroupList[groupIndex].groupIndex << hfTop->groupShift)) >> hfTop->groupShift);
        if (ftSwp->interGroupPortGroup.groupwisePortcount[edgeGroupIdx] <= 0) 
            continue;
        int startAddress = edgeGroupIdx  * maxRowsPerGroup;
        int entriesPerRow = get_entries_per_row(ftSwp->interGroupPortGroup.groupwisePortcount[edgeGroupIdx], maxRowsPerGroup);
        fill_HFT_entries(startAddress, maxRowsPerGroup, entriesPerRow, ftSwp->interGroupPortGroup.groupwisePorts[edgeGroupIdx], 
            ftSwp->interGroupPortGroup.groupwisePortcount[edgeGroupIdx], hft);
    }
    for (groupIndex = 0; groupIndex < hfTop->maxCoreGroups; groupIndex++) {
        int coreGroupIdx = ((((hfTop->coreGroupList[groupIndex].groupType - 1) << hfTop->groupTypeShift) | 
            (hfTop->coreGroupList[groupIndex].groupIndex << hfTop->groupShift)) >> hfTop->groupShift);
        if (ftSwp->interGroupPortGroup.groupwisePortcount[coreGroupIdx] <= 0) 
            continue;
        int startAddress = coreGroupIdx  * maxRowsPerGroup;
        int entriesPerRow = get_entries_per_row(ftSwp->interGroupPortGroup.groupwisePortcount[coreGroupIdx], maxRowsPerGroup);
        fill_HFT_entries(startAddress, maxRowsPerGroup, entriesPerRow, ftSwp->interGroupPortGroup.groupwisePorts[coreGroupIdx], 
            ftSwp->interGroupPortGroup.groupwisePortcount[coreGroupIdx], hft);
    }
    
    //--------------------------------------- DUMP HFT--------------------------------------------------------
    if (sm_config.hierarchicalFTreeRouting.debug > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_MEDIUM) {
        dump_HFT_to_file(switchp, hft, HFT_DUMP_FILE_PATH);
        IB_LOG_INFINI_INFO_FMT(__func__, "Inter group URT generation completed for %s", sm_nodeDescString(switchp));
    }
    return VSTATUS_OK;
}

static Status_t get_connected_edge_group(Topology_t * topop, HierarchicalFattreeTopology_t * hfTop, Group_t * ftGroup, Node_t * switchp, int * connectedEdgeGroups)
{
    FattreeSwitch_t * ftSwp = (FattreeSwitch_t *)switchp->routingData;
    int p;
    int totalEdgeGroupConnected = 0;
    int ngbrGroupIdx;
    if (!connectedEdgeGroups) return VSTATUS_BAD;
    for (p = bitset_find_first_one(&ftSwp->switchp->downLinks); p >= 0; p = bitset_find_next_one(&ftSwp->switchp->downLinks, p + 1)) {
        Port_t * pPort = sm_find_port(topop, ftSwp->switchp->index, p);
        if (!sm_valid_port(pPort) || pPort->state <= IB_PORT_DOWN)
            continue;
        if (pPort != NULL) {
            Node_t * neighbor = sm_find_node(topop, pPort->nodeno);
            if ((neighbor) && (neighbor->routingData) && (neighbor->nodeInfo.NodeType == NI_TYPE_SWITCH)) {
                FattreeSwitch_t * neighborFtSwp = (FattreeSwitch_t *)neighbor->routingData;
                if ((neighborFtSwp->groupType == GROUP_TYPE_EDGE) || (neighborFtSwp->swType == GROUP_BIT_SW_TYP_EDGE)) {
                    ngbrGroupIdx = ((((neighborFtSwp->groupType - 1) << hfTop->groupTypeShift) | 
                        ((neighborFtSwp->groupIndex) << hfTop->groupShift)) >> hfTop->groupShift);
                    if ((ngbrGroupIdx <= 0) || (ngbrGroupIdx >= MAX_GROUPS)) {
                        return VSTATUS_BAD;
                    }

                    if (connectedEdgeGroups[ngbrGroupIdx - 1] != ngbrGroupIdx) {
                        connectedEdgeGroups[ngbrGroupIdx - 1] = ngbrGroupIdx;
                        totalEdgeGroupConnected++;
                    }
                } else {
                    IB_LOG_ERROR_FMT(__func__, "Incorrect type of switch is connected to %s (group type: %d, group Index %d, switch type: %d, "
                        "switch index: %d). Neighbor node is %s (group type: %d, group Index %d, switch type: %d, switch index: %d)",
                        sm_nodeDescString(switchp), ftSwp->groupType, ftSwp->groupIndex, ftSwp->swType, ftSwp->swIdx,
                        sm_nodeDescString(neighborFtSwp->switchp), neighborFtSwp->groupType, neighborFtSwp->groupIndex, 
                        neighborFtSwp->swType, neighborFtSwp->swIdx);
                    return VSTATUS_BAD;
                }
            } else {
                IB_LOG_ERROR_FMT(__func__, "Neighbor switch or routing data is null for switch %s port %d"FMT_PN,
                    sm_nodeDescString(ftSwp->switchp), p, sm_GetLogPortName(pPort));
                return VSTATUS_BAD;
            }
        }
    }
    if (totalEdgeGroupConnected > 1) {
        IB_LOG_ERROR_FMT(__func__, "Switch %s is connected to %d edge groups. Error in physical topology.", 
            sm_nodeDescString(ftSwp->switchp), totalEdgeGroupConnected);
        return VSTATUS_BAD;
    } else if (totalEdgeGroupConnected <= 0) {
        IB_LOG_ERROR_FMT(__func__, "Switch %s is connected to 0 edge groups. Error in 3 tier hierarchical fat tree topology.", 
            sm_nodeDescString(ftSwp->switchp));
        return VSTATUS_BAD;
    }
    // Only 1 edge group is connected and it is moved to the first place in the array. For Fault handling this line may needed to be modified. 
    connectedEdgeGroups[0] = ngbrGroupIdx; 
    return VSTATUS_OK;
}

static Status_t generate_core_group_edge_switch_intra_group_table(Topology_t * topop, HierarchicalFattreeTopology_t * hfTop, Group_t * ftGroup, Node_t * switchp)
{
    if (sm_config.hierarchicalFTreeRouting.debug > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_MEDIUM) {
        IB_LOG_INFINI_INFO_FMT(__func__, "Intra group URT generation started for %s", sm_nodeDescString(switchp));
    }
    if (!switchp)
        return VSTATUS_BAD;
    FattreeSwitch_t * ftSwp = (FattreeSwitch_t *)switchp->routingData;
    if (!ftSwp)
        return VSTATUS_BAD;
    Status_t status = VSTATUS_OK;
    STL_HFT_DATA * hft;
    int p, i;
    ftSwp->intraEdgeGroupPortGroup = (PerIntraGroupSwitchPortGroup_t){ .maxPortCount = 0, .switchwisePortcount = {0}, .switchwisePorts = {0} };
    Group_t* connectedEdgeGroup = &hfTop->edgeGroupList[ftSwp->secondaryGroupIndex-1];
    for (i = 0; i < connectedEdgeGroup->totalEdgeSwitch; i++) {
        int edgeSwitchIdx = (((connectedEdgeGroup->edgeSwitches[i].swType) << hfTop->switchTypeShift) | 
            ((connectedEdgeGroup->edgeSwitches[i].swIdx) << hfTop->switchShift)) >> hfTop->bitForHFIs;
        if (connectedEdgeGroup->edgeSwitches[i].switchp) {
            status = get_intra_group_switchwise_port_group(topop, hfTop, ftSwp, &ftSwp->intraEdgeGroupPortGroup, TRUE, TRUE, &connectedEdgeGroup->edgeSwitches[i]);
            if (status != VSTATUS_OK) {
                IB_LOG_ERROR_FMT(__func__, "Failed to compute intra group switch wise port group for switch %s to switch %s", sm_nodeDescString(switchp), 
                    sm_nodeDescString(connectedEdgeGroup->edgeSwitches[i].switchp));
            }
        }
    }
    ftSwp->intraGroupPortGroup = (PerIntraGroupSwitchPortGroup_t){ .maxPortCount = 0, .switchwisePortcount = {0}, .switchwisePorts = {0} };
    for (i = 0; i < ftGroup->totalEdgeSwitch; i++) {
        int edgeSwitchIdx = (((ftGroup->edgeSwitches[i].swType) << hfTop->switchTypeShift) | 
            ((ftGroup->edgeSwitches[i].swIdx) << hfTop->switchShift)) >> hfTop->bitForHFIs;
        if (edgeSwitchIdx == ftSwp->swIdx)
            continue;
        if (ftGroup->edgeSwitches[i].switchp) {
            status = get_intra_group_switchwise_port_group(topop, hfTop, ftSwp, &ftSwp->intraGroupPortGroup, TRUE, TRUE, &ftGroup->edgeSwitches[i]);
            if (status != VSTATUS_OK) {
                IB_LOG_ERROR_FMT(__func__, "Failed to compute intra group switch wise port group for switch %s to switch %s", sm_nodeDescString(switchp), 
                    sm_nodeDescString(ftGroup->edgeSwitches[i].switchp));
            }
        }
    }
    for (i = 0; i < ftGroup->totalAggSwitch; i++) {
        int aggSwitchIdx = (((ftGroup->aggSwitches[i].swType) << hfTop->switchTypeShift) | 
            ((ftGroup->aggSwitches[i].swIdx) << hfTop->switchShift)) >> hfTop->bitForHFIs;
        if (ftGroup->aggSwitches[i].switchp) {
            status = get_intra_group_switchwise_port_group(topop, hfTop, ftSwp, &ftSwp->intraGroupPortGroup, TRUE, TRUE, &ftGroup->aggSwitches[i]);
            if (status != VSTATUS_OK) {
                IB_LOG_ERROR_FMT(__func__, "Failed to compute intra group switch wise port group for switch %s to switch %s", sm_nodeDescString(switchp), 
                    sm_nodeDescString(ftGroup->aggSwitches[i].switchp));
            }
        }
    }
    int maxRowsPerIntraGroupSwitch = get_num_rows_min(switchp->switchInfo.HierarchicalFDBCap / OPORTS_PER_FDB_ENTRY, 
        MAX(ftSwp->intraEdgeGroupPortGroup.maxPortCount, ftSwp->intraGroupPortGroup.maxPortCount));

    //First half of this URT is used for accommodating the directly connected edge group edge switches
    hft = initialize_HFT_for_route_data(switchp, 1024 / maxRowsPerIntraGroupSwitch, maxRowsPerIntraGroupSwitch, FDB_ENTRY_8, INTRA_GROUP_TABLE); 
    if (hft == NULL) {
        IB_LOG_ERROR_FMT(__func__, "Failed to initialize HFT route data for INTRA_GROUP_TABLE table of switch-%s", sm_nodeDescString(switchp));
        return status;
    }
    // Only packets from the ports connected to HFIs and the cport are handled through intra group table.
    for (p = bitset_find_first_one(&ftSwp->switchp->downLinks); p >= 0; p = bitset_find_next_one(&ftSwp->switchp->downLinks, p + 1)) {
        StlAddPortToPortMask(hft->Ports, p);
    }
    for (p = bitset_find_first_one(&ftSwp->switchp->upLinks); p >= 0; p = bitset_find_next_one(&ftSwp->switchp->upLinks, p + 1)) {
        StlAddPortToPortMask(hft->Ports, p);
    }
    StlAddPortToPortMask(hft->Ports, 0);
    //------------------------------------------------ Setup control table. ----------------------------------------------------------------------------------------
    status = generate_control_tables(topop, hfTop, switchp);
    if (status != VSTATUS_OK) {
        IB_LOG_ERROR_FMT(__func__, "Failed to generate control tables for switch %s", sm_nodeDescString(switchp));
        return status;
    }
    status = allocate_intra_group_table_control(topop, switchp, maxRowsPerIntraGroupSwitch);
    if (status != VSTATUS_OK) {
        IB_LOG_ERROR_FMT(__func__, "Failed to allocateIntraGroupTableControl for switch %s", sm_nodeDescString(switchp));
        return status;
    }
    // Generate the URT entries for directly connected edge group
    for (i = 0; i < connectedEdgeGroup->totalEdgeSwitch; i++) {
        int edgeSwitchIdx = (((connectedEdgeGroup->edgeSwitches[i].swType) << hfTop->switchTypeShift) | 
            ((connectedEdgeGroup->edgeSwitches[i].swIdx) << hfTop->switchShift)) >> hfTop->bitForHFIs;
        if (ftSwp->intraEdgeGroupPortGroup.switchwisePortcount[edgeSwitchIdx] > 0) {
            int startAddress = (edgeSwitchIdx  * maxRowsPerIntraGroupSwitch);
            int entriesPerRow = get_entries_per_row(ftSwp->intraEdgeGroupPortGroup.switchwisePortcount[edgeSwitchIdx], maxRowsPerIntraGroupSwitch);
            fill_HFT_entries(startAddress, maxRowsPerIntraGroupSwitch, entriesPerRow, ftSwp->intraEdgeGroupPortGroup.switchwisePorts[edgeSwitchIdx], 
                ftSwp->intraEdgeGroupPortGroup.switchwisePortcount[edgeSwitchIdx], hft);
        }
    }

    // Generate the Intragroup URT entries
    for (i = 0; i < ftGroup->totalEdgeSwitch; i++) {
        int edgeSwitchIdx = (((ftGroup->edgeSwitches[i].swType) << hfTop->switchTypeShift) | 
            ((ftGroup->edgeSwitches[i].swIdx) << hfTop->switchShift)) >> hfTop->bitForHFIs;
        if ((edgeSwitchIdx == ftSwp->swIdx) || (ftSwp->intraGroupPortGroup.switchwisePortcount[edgeSwitchIdx] <= 0))
            continue;
        int startAddress = ((1 << HLID_SWITCH_IN_GROUP_BITS_16B) | (edgeSwitchIdx))  * maxRowsPerIntraGroupSwitch;
        int entriesPerRow = get_entries_per_row(ftSwp->intraGroupPortGroup.switchwisePortcount[edgeSwitchIdx], maxRowsPerIntraGroupSwitch);
        fill_HFT_entries(startAddress, maxRowsPerIntraGroupSwitch, entriesPerRow, ftSwp->intraGroupPortGroup.switchwisePorts[edgeSwitchIdx], 
            ftSwp->intraGroupPortGroup.switchwisePortcount[edgeSwitchIdx], hft);
    }
    for (i = 0; i < ftGroup->totalAggSwitch; i++) {
        int aggSwitchIdx = (((ftGroup->aggSwitches[i].swType) << hfTop->switchTypeShift) | 
            ((ftGroup->aggSwitches[i].swIdx) << hfTop->switchShift)) >> hfTop->bitForHFIs;
        if (ftSwp->intraGroupPortGroup.switchwisePortcount[aggSwitchIdx] <= 0) continue;
        int startAddress = ((1 << HLID_SWITCH_IN_GROUP_BITS_16B) | (aggSwitchIdx))  * maxRowsPerIntraGroupSwitch;
        int entriesPerRow = get_entries_per_row(ftSwp->intraGroupPortGroup.switchwisePortcount[aggSwitchIdx], maxRowsPerIntraGroupSwitch);
        fill_HFT_entries(startAddress, maxRowsPerIntraGroupSwitch, entriesPerRow, ftSwp->intraGroupPortGroup.switchwisePorts[aggSwitchIdx], 
            ftSwp->intraGroupPortGroup.switchwisePortcount[aggSwitchIdx], hft);
    }
    //--------------------------------------- DUMP HFT--------------------------------------------------------------------------------------------------------
    if (sm_config.hierarchicalFTreeRouting.debug > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_MEDIUM) {
        dump_HFT_to_file(switchp, hft, HFT_DUMP_FILE_PATH);
        IB_LOG_INFINI_INFO_FMT(__func__, "Intragroup URT generation for %s completed", sm_nodeDescString(switchp));
    }

    return status;
}

static Status_t generate_core_group_edge_switch_inter_group_table(Topology_t * topop, HierarchicalFattreeTopology_t * hfTop, Group_t * ftGroup, Node_t * switchp)
{
    if (sm_config.hierarchicalFTreeRouting.debug > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_MEDIUM) {
        IB_LOG_INFINI_INFO_FMT(__func__, "Inter group URT generation started for %s", sm_nodeDescString(switchp));
    }
    FattreeSwitch_t * ftSwp = (FattreeSwitch_t *)switchp->routingData;
    Status_t status = VSTATUS_OK;
    STL_HFT_DATA * hft;
    int p, i, groupIndex;
    ftSwp->interGroupPortGroup = (PerGroupPortGroup_t){ .maxPortCount = 0, .groupwisePorts = {0}, .groupwisePortcount = {0} };
    get_group_wise_port_group(topop, hfTop, ftSwp, &ftSwp->interGroupPortGroup, TRUE, TRUE);
    int maxRowsPerGroup = get_num_rows_min(switchp->switchInfo.HierarchicalFDBCap / OPORTS_PER_FDB_ENTRY, ftSwp->interGroupPortGroup.maxPortCount);
    hft = initialize_HFT_for_route_data(switchp, MAX_GROUPS, maxRowsPerGroup, FDB_ENTRY_8, INTER_GROUP_TABLE);
    if (hft == NULL) {
        IB_LOG_ERROR_FMT(__func__, "Failed to initialize HFT route data for INTER_GROUP_TABLE table of switch-%s", sm_nodeDescString(switchp));
        return status;
    }
    // Only packets from the ports directly connected to the directlyConnectedEdgeGroup and the cport are handled through intra group table.
    for (i = 0, p = bitset_find_first_one(&ftSwp->switchp->downLinks); p >= 0; p = bitset_find_next_one(&ftSwp->switchp->downLinks, p + 1)) {
        StlAddPortToPortMask(hft->Ports, p);
    }
    for (i = 0, p = bitset_find_first_one(&ftSwp->switchp->upLinks); p >= 0; p = bitset_find_next_one(&ftSwp->switchp->upLinks, p + 1)) {
        StlAddPortToPortMask(hft->Ports, p);
    }
    StlAddPortToPortMask(hft->Ports, 0);
    //------------------------------------------------ Setup control table. ----------------------------------------------------------------------------------------
    status = generate_control_tables(topop, hfTop, switchp);
    if (status != VSTATUS_OK) {
        IB_LOG_ERROR_FMT(__func__, "Failed to generate control tables for switch %s", sm_nodeDescString(switchp));
        return status;
    }
    status = allocate_inter_group_table_control(topop, switchp, maxRowsPerGroup);
    if (status != VSTATUS_OK) {
        IB_LOG_ERROR_FMT(__func__, "Failed to allocate Inter Group Table Control for switch %s", sm_nodeDescString(switchp));
        return status;
    }
    // Generate the Intergroup URT entries
    for (groupIndex = 0; groupIndex < hfTop->maxEdgeGroups; groupIndex++) {
        int edgeGroupIdx = ((((hfTop->edgeGroupList[groupIndex].groupType - 1) << hfTop->groupTypeShift) | 
            (hfTop->edgeGroupList[groupIndex].groupIndex << hfTop->groupShift)) >> hfTop->groupShift);
        if (ftSwp->interGroupPortGroup.groupwisePortcount[edgeGroupIdx] <= 0) 
            continue;
        int startAddress = edgeGroupIdx  * maxRowsPerGroup;
        int entriesPerRow = get_entries_per_row(ftSwp->interGroupPortGroup.groupwisePortcount[edgeGroupIdx], maxRowsPerGroup);
        fill_HFT_entries(startAddress, maxRowsPerGroup, entriesPerRow, ftSwp->interGroupPortGroup.groupwisePorts[edgeGroupIdx], 
            ftSwp->interGroupPortGroup.groupwisePortcount[edgeGroupIdx], hft);
    }
    for (groupIndex = 0; groupIndex < hfTop->maxCoreGroups; groupIndex++) {
        int coreGroupIdx = ((((hfTop->coreGroupList[groupIndex].groupType - 1) << hfTop->groupTypeShift) | 
            (hfTop->coreGroupList[groupIndex].groupIndex << hfTop->groupShift)) >> hfTop->groupShift);
        if (ftSwp->interGroupPortGroup.groupwisePortcount[coreGroupIdx] <= 0) 
            continue;
        int startAddress = coreGroupIdx  * maxRowsPerGroup;
        int entriesPerRow = get_entries_per_row(ftSwp->interGroupPortGroup.groupwisePortcount[coreGroupIdx], maxRowsPerGroup);
        fill_HFT_entries(startAddress, maxRowsPerGroup, entriesPerRow, ftSwp->interGroupPortGroup.groupwisePorts[coreGroupIdx], 
            ftSwp->interGroupPortGroup.groupwisePortcount[coreGroupIdx], hft);
    }
    // DUMP HFT
    if (sm_config.hierarchicalFTreeRouting.debug  > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_MEDIUM) {
        dump_HFT_to_file(switchp, hft, HFT_DUMP_FILE_PATH);
        IB_LOG_INFINI_INFO_FMT(__func__, "Inter group URT generation for %s completed", sm_nodeDescString(switchp));
    }
    return VSTATUS_OK;
}

static Status_t generate_core_group_agg_switch_inter_group_table(Topology_t * topop, HierarchicalFattreeTopology_t * hfTop, 
        Group_t * ftGroup, Node_t * switchp)
{
    if (sm_config.hierarchicalFTreeRouting.debug > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_MEDIUM) {
        IB_LOG_INFINI_INFO_FMT(__func__, "Inter group URT table generation started for %s", sm_nodeDescString(switchp));
    }
    FattreeSwitch_t * ftSwp = (FattreeSwitch_t *)switchp->routingData;
    Status_t status = VSTATUS_OK;
    STL_HFT_DATA * hft;
    int p, groupIndex;
    ftSwp->interGroupPortGroup = (PerGroupPortGroup_t){ .maxPortCount = 0, .groupwisePorts = {0}, .groupwisePortcount = {0} };
    get_group_wise_port_group(topop, hfTop, ftSwp, &ftSwp->interGroupPortGroup, FALSE, TRUE);
    int maxRowsPerGroup = get_num_rows_min(switchp->switchInfo.HierarchicalFDBCap / OPORTS_PER_FDB_ENTRY, ftSwp->interGroupPortGroup.maxPortCount);
    hft = initialize_HFT_for_route_data(switchp, MAX_GROUPS, maxRowsPerGroup, FDB_ENTRY_8, INTER_GROUP_TABLE);
    if (hft == NULL) {
        IB_LOG_ERROR_FMT(__func__, "Failed to initialize HFT route data for INTER_GROUP_TABLE table of switch-%s", sm_nodeDescString(switchp));
        return status;
    }
    // Only packets from the ports connected to edge group agg switches and the cport are handled through intra group table.
    for (p = bitset_find_first_one(&ftSwp->switchp->downLinks); p >= 0; p = bitset_find_next_one(&ftSwp->switchp->downLinks, p + 1)) {
        StlAddPortToPortMask(hft->Ports, p);
    }
    StlAddPortToPortMask(hft->Ports, 0);
    // Setup control table
    status = generate_control_tables(topop, hfTop, switchp);
    if (status != VSTATUS_OK) {
        IB_LOG_ERROR_FMT(__func__, "Failed to generate control tables for switch %s", sm_nodeDescString(switchp));
        return status;
    }
    status = allocate_inter_group_table_control(topop, switchp, maxRowsPerGroup);
    if (status != VSTATUS_OK) {
        IB_LOG_ERROR_FMT(__func__, "Failed to allocateInterGroupTableControl for switch %s", sm_nodeDescString(switchp));
        return status;
    }
    // Generate the Intergroup URT entries
    for (groupIndex = 0; groupIndex < hfTop->maxEdgeGroups; groupIndex++) {
        int edgeGroupIdx = ((((hfTop->edgeGroupList[groupIndex].groupType - 1) << hfTop->groupTypeShift) | 
            (hfTop->edgeGroupList[groupIndex].groupIndex << hfTop->groupShift)) >> hfTop->groupShift);
        if (ftSwp->interGroupPortGroup.groupwisePortcount[edgeGroupIdx] <= 0) 
            continue;
        int startAddress = edgeGroupIdx  * maxRowsPerGroup;
        int entriesPerRow = get_entries_per_row(ftSwp->interGroupPortGroup.groupwisePortcount[edgeGroupIdx], maxRowsPerGroup);
        fill_HFT_entries(startAddress, maxRowsPerGroup, entriesPerRow, ftSwp->interGroupPortGroup.groupwisePorts[edgeGroupIdx], 
            ftSwp->interGroupPortGroup.groupwisePortcount[edgeGroupIdx], hft);
    }
    for (groupIndex = 0; groupIndex < hfTop->maxCoreGroups; groupIndex++) {
        int coreGroupIdx = ((((hfTop->coreGroupList[groupIndex].groupType - 1) << hfTop->groupTypeShift) | 
            (hfTop->coreGroupList[groupIndex].groupIndex << hfTop->groupShift)) >> hfTop->groupShift);
        if (ftSwp->interGroupPortGroup.groupwisePortcount[coreGroupIdx] <= 0) 
            continue;
        int startAddress = coreGroupIdx  * maxRowsPerGroup;
        int entriesPerRow = get_entries_per_row(ftSwp->interGroupPortGroup.groupwisePortcount[coreGroupIdx], maxRowsPerGroup);
        fill_HFT_entries(startAddress, maxRowsPerGroup, entriesPerRow, ftSwp->interGroupPortGroup.groupwisePorts[coreGroupIdx], 
            ftSwp->interGroupPortGroup.groupwisePortcount[coreGroupIdx], hft);
    }
    if (sm_config.hierarchicalFTreeRouting.debug > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_MEDIUM) {
        dump_HFT_to_file(switchp, hft, HFT_DUMP_FILE_PATH);
        IB_LOG_INFINI_INFO_FMT(__func__, "Intergroup URT generation for %s completed", sm_nodeDescString(switchp));
    }
    return status;
}

static Status_t generate_edge_or_core_group_agg_switch_intra_group_table(Topology_t * topop, HierarchicalFattreeTopology_t * 
    hfTop, Group_t * ftGroup, Node_t * switchp)
{
    if (sm_config.hierarchicalFTreeRouting.debug > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_MEDIUM) {
        IB_LOG_INFINI_INFO_FMT(__func__, "Intra group URT generation started for %s", sm_nodeDescString(switchp));
    }
    if (!switchp) {
        return VSTATUS_BAD;
    }
    FattreeSwitch_t * ftSwp = (FattreeSwitch_t *)switchp->routingData;
    if (!ftSwp) {
        return VSTATUS_BAD;
    }
    Status_t status = VSTATUS_OK;
    STL_HFT_DATA * hft;
    int p, i;
    ftSwp->intraGroupPortGroup = (PerIntraGroupSwitchPortGroup_t){ .maxPortCount = 0, .switchwisePortcount = {0}, .switchwisePorts = {0} };
    for (i = 0; i < ftGroup->totalEdgeSwitch; i++) {
        int edgeSwitchIdx = (((ftGroup->edgeSwitches[i].swType) << hfTop->switchTypeShift) | 
            ((ftGroup->edgeSwitches[i].swIdx) << hfTop->switchShift)) >> hfTop->bitForHFIs;
        if (ftGroup->edgeSwitches[i].switchp) {
            status = get_intra_group_switchwise_port_group(topop, hfTop, ftSwp, &ftSwp->intraGroupPortGroup, TRUE, TRUE, &ftGroup->edgeSwitches[i]);
            if (status != VSTATUS_OK) {
                IB_LOG_ERROR_FMT(__func__, "Failed to compute intra group switch wise port group for switch %s to switch %s", sm_nodeDescString(switchp), 
                    sm_nodeDescString(ftGroup->edgeSwitches[i].switchp));
            }
        }
    }
    for (i = 0; i < ftGroup->totalAggSwitch; i++) {
        int aggSwitchIdx = (((ftGroup->aggSwitches[i].swType) << hfTop->switchTypeShift) | 
            ((ftGroup->aggSwitches[i].swIdx) << hfTop->switchShift)) >> hfTop->bitForHFIs;
        if (aggSwitchIdx == ftSwp->swIdx)
            continue;
        if (ftGroup->aggSwitches[i].switchp) {
            status = get_intra_group_switchwise_port_group(topop, hfTop, ftSwp, &ftSwp->intraGroupPortGroup, FALSE, TRUE, &ftGroup->aggSwitches[i]);
            if (status != VSTATUS_OK) {
                IB_LOG_ERROR_FMT(__func__, "Failed to compute intra group switch wise port group for switch %s to switch %s", sm_nodeDescString(switchp), 
                    sm_nodeDescString(ftGroup->aggSwitches[i].switchp));
            }
        }
    }
    int maxRowsPerIntraGroupSwitch = get_num_rows_min(switchp->switchInfo.HierarchicalFDBCap / OPORTS_PER_FDB_ENTRY, 
        ftSwp->intraGroupPortGroup.maxPortCount);
    hft = initialize_HFT_for_route_data(switchp, MAX_SWITCH_IN_GROUPS, maxRowsPerIntraGroupSwitch, FDB_ENTRY_8, INTRA_GROUP_TABLE);
    if (hft == NULL) {
        IB_LOG_ERROR_FMT(__func__, "Failed to initialize HFT route data for INTRA_GROUP_TABLE table of switch-%s", sm_nodeDescString(switchp));
        return status;
    }
    // Only packets from the ports connected to HFIs and the cport are handled through intra group table.
    for (p = bitset_find_first_one(&ftSwp->switchp->downLinks); p >= 0; p = bitset_find_next_one(&ftSwp->switchp->downLinks, p + 1)) {
        StlAddPortToPortMask(hft->Ports, p);
    }
    StlAddPortToPortMask(hft->Ports, 0);
    // Setup control table
    status = generate_control_tables(topop, hfTop, switchp);
    if (status != VSTATUS_OK) {
        IB_LOG_ERROR_FMT(__func__, "Failed to generate control tables for switch %s", sm_nodeDescString(switchp));
        return status;
    }
    status = allocate_intra_group_table_control(topop, switchp, maxRowsPerIntraGroupSwitch);
    if (status != VSTATUS_OK) {
        IB_LOG_ERROR_FMT(__func__, "Failed to allocateIntraGroupTableControl for switch %s", sm_nodeDescString(switchp));
        return status;
    }
    // Generate the Intragroup URT entries
    int selfSwitchIdx = (((ftSwp->swType) << hfTop->switchTypeShift) | ((ftSwp->swIdx) << hfTop->switchShift)) >> hfTop->bitForHFIs;
    for (i = 0; i < ftGroup->totalEdgeSwitch; i++) {
        int edgeSwitchIdx = (((ftGroup->edgeSwitches[i].swType) << hfTop->switchTypeShift) | 
            ((ftGroup->edgeSwitches[i].swIdx) << hfTop->switchShift)) >> hfTop->bitForHFIs;
        int startAddress = edgeSwitchIdx  * maxRowsPerIntraGroupSwitch;
        int entriesPerRow = get_entries_per_row(ftSwp->intraGroupPortGroup.switchwisePortcount[edgeSwitchIdx], maxRowsPerIntraGroupSwitch);
        fill_HFT_entries(startAddress, maxRowsPerIntraGroupSwitch, entriesPerRow, ftSwp->intraGroupPortGroup.switchwisePorts[edgeSwitchIdx], 
            ftSwp->intraGroupPortGroup.switchwisePortcount[edgeSwitchIdx], hft);
    }
    for (i = 0; i < ftGroup->totalAggSwitch; i++) {
        int aggSwitchIdx = (((ftGroup->aggSwitches[i].swType) << hfTop->switchTypeShift) | 
            ((ftGroup->aggSwitches[i].swIdx) << hfTop->switchShift)) >> hfTop->bitForHFIs;
        if ((ftSwp->intraGroupPortGroup.switchwisePortcount[aggSwitchIdx] <= 0) || (aggSwitchIdx == selfSwitchIdx))
            continue;
        int startAddress = (aggSwitchIdx  * maxRowsPerIntraGroupSwitch);
        int entriesPerRow = get_entries_per_row(ftSwp->intraGroupPortGroup.switchwisePortcount[aggSwitchIdx], maxRowsPerIntraGroupSwitch);
        fill_HFT_entries(startAddress, maxRowsPerIntraGroupSwitch, entriesPerRow, ftSwp->intraGroupPortGroup.switchwisePorts[aggSwitchIdx], 
            ftSwp->intraGroupPortGroup.switchwisePortcount[aggSwitchIdx], hft);
    }
    //--------------------------------------- DUMP HFT--------------------------------------------------------
    if (sm_config.hierarchicalFTreeRouting.debug > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_MEDIUM) {
        dump_HFT_to_file(switchp, hft, HFT_DUMP_FILE_PATH);
        IB_LOG_INFINI_INFO_FMT(__func__, "Intragroup URT generation for %s completed", sm_nodeDescString(switchp));
    }

    return status;
}

static Status_t generate_switch_urts(Topology_t *topop, Node_t *switchp) {
    Status_t status = VSTATUS_OK;
    HierarchicalFattreeTopology_t *hfTop = (HierarchicalFattreeTopology_t *)topop->routingModule->data;
    FattreeSwitch_t *ftSwitchp = (FattreeSwitch_t *)switchp->routingData;
    if (!ftSwitchp) {
        IB_LOG_ERROR_FMT(__func__, "Routing data not found for switch %s", sm_nodeDescString(switchp));
        return VSTATUS_BAD;
    }
    if (!ftSwitchp->switchp)
        return status;
    int groupIndex = ftSwitchp->groupIndex-1;
    if (topop->maxTier <= 2) {
        if (ftSwitchp->swType == GROUP_BIT_SW_TYP_EDGE) {
            status = generate_terminal_table(topop, hfTop, ftSwitchp->switchp);
            if (status != VSTATUS_OK) {
                IB_LOG_ERROR_FMT(__func__, "Failed to generate terminal table for switch %s", sm_nodeDescString(ftSwitchp->switchp));
                return status;
            }
            status = generate_edge_group_edge_switch_intra_group_table(topop, hfTop, &hfTop->edgeGroupList[groupIndex], ftSwitchp->switchp);
            if (status != VSTATUS_OK) {
                IB_LOG_ERROR_FMT(__func__, "Failed to generate Intragroup table for switch %s", sm_nodeDescString(ftSwitchp->switchp));
                return status;
            }
        } else if (ftSwitchp->swType == GROUP_BIT_SW_TYP_AGG) {
            status = generate_terminal_table(topop, hfTop, ftSwitchp->switchp);
            if (status != VSTATUS_OK) {
                IB_LOG_ERROR_FMT(__func__, "Failed to generate terminal table for switch %s", sm_nodeDescString(ftSwitchp->switchp));
                return status;
            }
            status = generate_edge_or_core_group_agg_switch_intra_group_table(topop, hfTop, &hfTop->edgeGroupList[groupIndex], ftSwitchp->switchp);
            if (status != VSTATUS_OK) {
                IB_LOG_ERROR_FMT(__func__, "Failed to generate Intragroup table for switch %s", sm_nodeDescString(ftSwitchp->switchp));
                return status;
            }
        }
    } else if (topop->maxTier == 3) {
        if (ftSwitchp->groupType == GROUP_TYPE_CORE) {
            if (ftSwitchp->swType == GROUP_BIT_SW_TYP_EDGE) {
                status = generate_terminal_table(topop, hfTop, ftSwitchp->switchp);
                if (status != VSTATUS_OK) {
                    IB_LOG_ERROR_FMT(__func__, "Failed to generate terminal table for switch %s", sm_nodeDescString(ftSwitchp->switchp));
                    return status;
                }  
                status = generate_core_group_edge_switch_intra_group_table(topop, hfTop, &hfTop->coreGroupList[groupIndex], ftSwitchp->switchp);
                if (status != VSTATUS_OK) {
                    IB_LOG_ERROR_FMT(__func__, "Failed to generate Intragroup table for switch %s", sm_nodeDescString(ftSwitchp->switchp));
                    return status;
                }
                status = generate_core_group_edge_switch_inter_group_table(topop, hfTop, &hfTop->coreGroupList[groupIndex], ftSwitchp->switchp);
                if (status != VSTATUS_OK) {
                    IB_LOG_ERROR_FMT(__func__, "Failed to generate intergroup table for switch %s", sm_nodeDescString(ftSwitchp->switchp));
                    return status;
                }
            } else if (ftSwitchp->swType == GROUP_BIT_SW_TYP_AGG) {
                status = generate_terminal_table(topop, hfTop, ftSwitchp->switchp);
                if (status != VSTATUS_OK) {
                    IB_LOG_ERROR_FMT(__func__, "Failed to generate terminal table for switch %s", sm_nodeDescString(ftSwitchp->switchp));
                    return status;
                }
                status = generate_core_group_agg_switch_inter_group_table(topop, hfTop, &hfTop->coreGroupList[groupIndex], ftSwitchp->switchp);
                if (status != VSTATUS_OK) {
                    IB_LOG_ERROR_FMT(__func__, "Failed to generate Intragroup table for switch %s", sm_nodeDescString(ftSwitchp->switchp));
                    return status;
                }
                status = generate_edge_or_core_group_agg_switch_intra_group_table(topop, hfTop, &hfTop->coreGroupList[groupIndex], ftSwitchp->switchp);
                if (status != VSTATUS_OK) {
                    IB_LOG_ERROR_FMT(__func__, "Failed to generate intergroup table for switch %s", sm_nodeDescString(ftSwitchp->switchp));
                    return status;
                }
            }
        } else if (ftSwitchp->groupType == GROUP_TYPE_EDGE && ftSwitchp->swType == GROUP_BIT_SW_TYP_EDGE) {
            status = generate_terminal_table(topop, hfTop, ftSwitchp->switchp);
            if (status != VSTATUS_OK) {
                IB_LOG_ERROR_FMT(__func__, "Failed to generate terminal table for switch %s", sm_nodeDescString(ftSwitchp->switchp));
                return status;
            }
            status = generate_edge_group_edge_switch_intra_group_table(topop, hfTop, &hfTop->edgeGroupList[groupIndex], ftSwitchp->switchp);
            if (status != VSTATUS_OK) {
                IB_LOG_ERROR_FMT(__func__, "Failed to generate Intragroup table for switch %s", sm_nodeDescString(ftSwitchp->switchp));
                return status;
            }
            status = generate_edge_group_edge_switch_inter_group_table(topop, hfTop, &hfTop->edgeGroupList[groupIndex], ftSwitchp->switchp);
            if (status != VSTATUS_OK) {
                IB_LOG_ERROR_FMT(__func__, "Failed to generate intergroup table for switch %s", sm_nodeDescString(ftSwitchp->switchp));
                return status;
            } 
        } else {
            IB_LOG_ERROR_FMT(__func__, "Invalid switch type %d for switch %s", ftSwitchp->swType, sm_nodeDescString(ftSwitchp->switchp));
            return VSTATUS_BAD;
        }
    } else {
        IB_LOG_ERROR_FMT(__func__, "Error in urt generation for %s. Invalid tier count %d", 
                sm_nodeDescString(ftSwitchp->switchp), topop->maxTier);
        return VSTATUS_BAD;
    }
    return status;
}

static Status_t generate_tier3_urts(Topology_t * topop, HierarchicalFattreeTopology_t * hfTop)
{
    Status_t status = VSTATUS_OK;
    int groupIndex, swIndex;
    // Generating URTs for Core group switches
    for (groupIndex = 0; groupIndex < hfTop->maxCoreGroups; groupIndex++) {
        // Required for tier 4 fat tree
        for (swIndex = 0; swIndex < hfTop->coreGroupList[groupIndex].totalAggSwitch; swIndex++) {
            FattreeSwitch_t * ftSwitchp = &hfTop->coreGroupList[groupIndex].aggSwitches[swIndex];
            if (!ftSwitchp->switchp)
                continue;
            status = generate_terminal_table(topop, hfTop, ftSwitchp->switchp);
            if (status != VSTATUS_OK) {
                IB_LOG_ERROR_FMT(__func__, "Failed to generate terminal table for switch %s", sm_nodeDescString(ftSwitchp->switchp));
                return status;
            }
            status = generate_core_group_agg_switch_inter_group_table(topop, hfTop, &hfTop->coreGroupList[groupIndex], ftSwitchp->switchp);
            if (status != VSTATUS_OK) {
                IB_LOG_ERROR_FMT(__func__, "Failed to generate Intragroup table for switch %s", sm_nodeDescString(ftSwitchp->switchp));
                return status;
            }
            status = generate_edge_or_core_group_agg_switch_intra_group_table(topop, hfTop, &hfTop->coreGroupList[groupIndex], ftSwitchp->switchp);
            if (status != VSTATUS_OK) {
                IB_LOG_ERROR_FMT(__func__, "Failed to generate intergroup table for switch %s", sm_nodeDescString(ftSwitchp->switchp));
                return status;
            }
        }
        for (swIndex = 0; swIndex < hfTop->coreGroupList[groupIndex].totalEdgeSwitch; swIndex++) {
            FattreeSwitch_t * ftSwitchp = &hfTop->coreGroupList[groupIndex].edgeSwitches[swIndex];
            if (!ftSwitchp->switchp)
                continue;
            status = generate_terminal_table(topop, hfTop, ftSwitchp->switchp);
            if (status != VSTATUS_OK) {
                IB_LOG_ERROR_FMT(__func__, "Failed to generate terminal table for switch %s", sm_nodeDescString(ftSwitchp->switchp));
                return status;
            }
            status = generate_core_group_edge_switch_intra_group_table(topop, hfTop, &hfTop->coreGroupList[groupIndex], ftSwitchp->switchp);
            if (status != VSTATUS_OK) {
                IB_LOG_ERROR_FMT(__func__, "Failed to generate Intragroup table for switch %s", sm_nodeDescString(ftSwitchp->switchp));
                return status;
            }
            status = generate_core_group_edge_switch_inter_group_table(topop, hfTop, &hfTop->coreGroupList[groupIndex], ftSwitchp->switchp);
            if (status != VSTATUS_OK) {
                IB_LOG_ERROR_FMT(__func__, "Failed to generate intergroup table for switch %s", sm_nodeDescString(ftSwitchp->switchp));
                return status;
            }
        }
    }
    // Generating URTs for Edge group switches
    for (groupIndex = 0; groupIndex < hfTop->maxEdgeGroups; groupIndex++) {
        for (swIndex = 0; swIndex < hfTop->edgeGroupList[groupIndex].totalEdgeSwitch; swIndex++) {
            FattreeSwitch_t * ftSwitchp = &hfTop->edgeGroupList[groupIndex].edgeSwitches[swIndex];
            if (!ftSwitchp->switchp)
                continue;
            status = generate_terminal_table(topop, hfTop, ftSwitchp->switchp);
            if (status != VSTATUS_OK) {
                IB_LOG_ERROR_FMT(__func__, "Failed to generate terminal table for switch %s", sm_nodeDescString(ftSwitchp->switchp));
                return status;
            }
            status = generate_edge_group_edge_switch_intra_group_table(topop, hfTop, &hfTop->edgeGroupList[groupIndex], ftSwitchp->switchp);
            if (status != VSTATUS_OK) {
                IB_LOG_ERROR_FMT(__func__, "Failed to generate Intragroup table for switch %s", sm_nodeDescString(ftSwitchp->switchp));
                return status;
            }
            status = generate_edge_group_edge_switch_inter_group_table(topop, hfTop, &hfTop->edgeGroupList[groupIndex], ftSwitchp->switchp);
            if (status != VSTATUS_OK) {
                IB_LOG_ERROR_FMT(__func__, "Failed to generate intergroup table for switch %s", sm_nodeDescString(ftSwitchp->switchp));
                return status;
            }
        }
    }
    return VSTATUS_OK;
}


static Status_t generate_tier2_urts(Topology_t * topop, HierarchicalFattreeTopology_t * hfTop)
{
    Status_t status = VSTATUS_OK;
    int groupIndex, swIndex;
    // Generating URTs for Edge group switches
    for (groupIndex = 0; groupIndex < hfTop->maxEdgeGroups; groupIndex++) {
        for (swIndex = 0; swIndex < hfTop->edgeGroupList[groupIndex].totalAggSwitch; swIndex++) {
            FattreeSwitch_t * ftSwitchp = &hfTop->edgeGroupList[groupIndex].aggSwitches[swIndex];
            if (!ftSwitchp->switchp)
                continue;
            status = generate_terminal_table(topop, hfTop, ftSwitchp->switchp);
            if (status != VSTATUS_OK) {
                IB_LOG_ERROR_FMT(__func__, "Failed to generate terminal table for switch %s", sm_nodeDescString(ftSwitchp->switchp));
                return status;
            }
            status = generate_edge_or_core_group_agg_switch_intra_group_table(topop, hfTop, &hfTop->edgeGroupList[groupIndex], ftSwitchp->switchp);
            if (status != VSTATUS_OK) {
                IB_LOG_ERROR_FMT(__func__, "Failed to generate Intragroup table for switch %s", sm_nodeDescString(ftSwitchp->switchp));
                return status;
            }
        }
        for (swIndex = 0; swIndex < hfTop->edgeGroupList[groupIndex].totalEdgeSwitch; swIndex++) {
            FattreeSwitch_t * ftSwitchp = &hfTop->edgeGroupList[groupIndex].edgeSwitches[swIndex];
            if (!ftSwitchp->switchp)
                continue;
            status = generate_terminal_table(topop, hfTop, ftSwitchp->switchp);
            if (status != VSTATUS_OK) {
                IB_LOG_ERROR_FMT(__func__, "Failed to generate terminal table for switch %s", sm_nodeDescString(ftSwitchp->switchp));
                return status;
            }
            status = generate_edge_group_edge_switch_intra_group_table(topop, hfTop, &hfTop->edgeGroupList[groupIndex], ftSwitchp->switchp);
            if (status != VSTATUS_OK) {
                IB_LOG_ERROR_FMT(__func__, "Failed to generate Intragroup table for switch %s", sm_nodeDescString(ftSwitchp->switchp));
                return status;
            }
        }
    }
    return VSTATUS_OK;
}

static Status_t _init_switch_hfts(Topology_t * topop, int * routingNeeded, int * rebalance)
{
    Status_t status = VSTATUS_OK;
    if (!(topology_cost_path_changes ||  *rebalance))
        return VSTATUS_OK;
    if (topop != sm_topop) {
        IB_LOG_ERROR_FMT(__func__, "Topology data is null. Can not generate URT!!!! ");
        return VSTATUS_BAD;
    }
    HierarchicalFattreeTopology_t * hfTop = (HierarchicalFattreeTopology_t *)topop->routingModule->data;
    if (hfTop == NULL) {
        IB_LOG_ERROR_FMT(__func__, "Hierarchical fattree topology data is null. Can not generate URT!!!! ");
        return VSTATUS_BAD;
    }
    if (sm_config.hierarchicalFTreeRouting.tierCount != topop->maxTier) {
        IB_LOG_ERROR_FMT(__func__, "Configured max tier %d is not matching with the discovered topology max tier %d", 
            sm_config.hierarchicalFTreeRouting.tierCount, topop->maxTier);
        return VSTATUS_BAD;
    }
    if (sm_config.hierarchicalFTreeRouting.debug > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_LOW) {
        dump_discovery_statistics(topop);
    }
    if (topop->maxTier <= 2) {
        // two tier URT gen scheme
        generate_tier2_urts(topop, hfTop);
    } else if (topop->maxTier == 3) {
        // three tier URT gen scheme
        generate_tier3_urts(topop, hfTop);
    } else if (topop->maxTier == 4) {
        // 4 Tier Hierarchical Fattree needs a different abstract view of the topology and different URt generation schemes.
        IB_LOG_ERROR_FMT(__func__, "4 Tier Hierarchical Fattree is not supported yet!!!");
        return VSTATUS_BAD;
    } else {
        IB_LOG_ERROR_FMT(__func__, "Hierarchical Fattree of tier %d is not supported!!", topop->maxTier);
        return VSTATUS_BAD;
    }


    *rebalance = 1;
    routing_recalculated = 1;
    return status;
}

static boolean _handle_fabric_change(Topology_t * topop, Node_t * oldSwitchp, Node_t * switchp)
{
    IB_LOG_WARN_FMT(__func__, "%s", sm_nodeDescString(switchp));
    Status_t status = generate_switch_urts(topop, switchp);
    if (status != VSTATUS_OK) {
        IB_LOG_ERROR_FMT(__func__, "Failed to generate URT for switch %s", sm_nodeDescString(switchp));
        return FALSE;
    }
    return 1;
}

static Status_t _route_old_switch(Topology_t *src_topop, Topology_t *dst_topop, Node_t *switchp)
{
	Status_t status=VSTATUS_OK;
	Node_t   *oldNodep;


	if (switchp->switchInfo.RoutingMode.Enabled != STL_ROUTE_HIERARCHICAL) {
		IB_LOG_ERROR_FMT(__func__, "switch doesn't support hft %s",
			   sm_nodeDescString(switchp));
		return VSTATUS_BAD;
	}

	// This func requires dst_topop == sm_topop
	if (dst_topop != sm_topop) {
		IB_LOG_ERROR_FMT(__func__, "This function only works for dst_topop == sm_topop");
		return VSTATUS_ILLPARM;
	}

	if (dst_topop->routingModule->funcs.check_switch_path_change(src_topop, dst_topop, switchp)) {
		if (sm_config.sm_debug_routing)
			IB_LOG_INFINI_INFO_FMT(__func__,
				"Full HFT send switch with path change %s", sm_nodeDescString(switchp));
        status = generate_switch_urts(dst_topop, switchp);
        if (status != VSTATUS_OK) {
            IB_LOG_ERROR_FMT(__func__, "Failed to generate URT for switch %s", sm_nodeDescString(switchp));
            return VSTATUS_BAD;
        }
		return sm_send_hfts(dst_topop, switchp);
	}

	oldNodep = sm_find_guid(src_topop, switchp->nodeInfo.NodeGUID);
	if (!oldNodep) {
		IB_LOG_ERROR_FMT(__func__, "switch not found in old topology %s",
			   sm_nodeDescString(switchp));
		return VSTATUS_BAD;
	}

	// Note: we are here because there was not a change in the topology
	// which caused cost matrix to change.  Still need to determine if we
	// have lost redundant ISL or HFI.
	if (switchp->initPorts.nset_m ||
	   !bitset_equal(&switchp->activePorts, &oldNodep->activePorts)) {
		// Active ports changed or moved, send HFTs for this switch.
		if (dst_topop->routingModule->funcs.handle_fabric_change(dst_topop, oldNodep, switchp)) {
			if (sm_config.sm_debug_routing)
				IB_LOG_INFINI_INFO_FMT(__func__,
					"Handle Fabric Change HFT update for %s", sm_nodeDescString(switchp));
			return sm_check_hft_send(dst_topop, switchp);
		}
	}

	if (sm_config.sm_debug_routing)
		IB_LOG_INFINI_INFO_FMT(__func__, "Copy old HFTs for switch %s", sm_nodeDescString(switchp));

	sm_copy_hfts(dst_topop, switchp, oldNodep);

	return status;
}

static Status_t _write_full_hfts_LR(Topology_t * topop, SwitchList_t * swlist, int rebalance)
{
	SwitchList_t *sw;
	Status_t hstatus;
	Status_t status = VSTATUS_OK;

	for_switch_list_switches(swlist, sw) {
		if (bitset_test(&old_switchesInUse, sw->switchp->swIdx) &&
			!sm_config.force_rebalance && !rebalance)
				continue;

        status = generate_switch_urts(topop, sw->switchp);
        if (status != VSTATUS_OK) {
            IB_LOG_ERROR_FMT(__func__, "Failed to generate URT for switch %s", sm_nodeDescString(sw->switchp));
            return VSTATUS_BAD;
        }

		if ((hstatus = sm_send_hfts(topop, sw->switchp)) != VSTATUS_OK) {
			status = hstatus;
		}
	}
	return status;
}


//******************************** Hierarchical fattree topology telemetry related functions start ******************************************/

static boolean _fill_stl_switch_telemetry_exchange(Topology_t * topop, Node_t * nodep, uint8_t portIndex, 
    STL_SWITCH_TELEM_EXG_CONFIG * tec, STL_SWITCH_TELEM_EXG_TX_PORT_BLK * teb, STL_PORTMASK * portmask, boolean * allPorts,
    STL_PORT_INFO_EXTENSION * pie)
{
    int i;
    Port_t 	*oportp = NULL;
    HierarchicalFattreeTopology_t * hfTop = (HierarchicalFattreeTopology_t *)topop->routingModule->data;
    memset((void*)portmask, 0, sizeof(STL_PORTMASK) * STL_MAX_PORTMASK);
	memset((void*)teb, 0, sizeof(STL_SWITCH_TELEM_EXG_TX_PORT_BLK));

    if (hfTop == NULL) {
        IB_LOG_ERROR_FMT(__func__, "Hierarchical fattree topology data is null for switch %s. Can not generate telemetry configuration!!!!",
            sm_nodeDescString(nodep));
        return VSTATUS_BAD;
    }

    FattreeSwitch_t * ftSwp = (FattreeSwitch_t *)nodep->routingData;
    if (ftSwp == NULL) {
        IB_LOG_ERROR_FMT(__func__, "Hierarchical fattree switch routing data is null for switch %s. Can not generate telemetry configuration!!!!", 
            sm_nodeDescString(nodep));
        return VSTATUS_BAD;
    }

    Port_t * pPort = sm_find_port(topop, ftSwp->switchp->index, portIndex);
    if (!pPort) {
        IB_LOG_ERROR_FMT(__func__, "Telemetry configuration Failed. Port %d on switch %s is null.", 
            portIndex, sm_nodeDescString(ftSwp->switchp));
        return VSTATUS_BAD;
    }

    Node_t* neighborSwitchp = sm_find_node(topop, pPort->nodeno);
	if (!neighborSwitchp) {
        if (sm_config.hierarchicalFTreeRouting.debug > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_LOW) {
            IB_LOG_INFINI_INFO_FMT(__func__, "No neighbor found for switch %s port %d"FMT_PN". Telemetry disabled.",
            sm_nodeDescString(nodep), pPort->index, sm_GetLogPortName(pPort));
        }		
        sm_disable_port_telemetry(topop, nodep, portIndex, tec, teb, portmask, pie);
        StlAddPortToPortMask(portmask, portIndex); 
        return VSTATUS_OK;
	}

    if (sm_config.telem_exchange.enable == 0) {
        IB_LOG_INFINI_INFO_FMT(__func__, "Telemetry configuration is disabled for switch %s port %d"FMT_PN".",
            sm_nodeDescString(nodep), pPort->index, sm_GetLogPortName(pPort));
        sm_disable_port_telemetry(topop, nodep, portIndex, tec, teb, portmask, pie);
        for (i = 1; i <= nodep->nodeInfo.NumPorts; i++) {
            oportp = sm_get_port(nodep, i);
		    if (!sm_valid_port(oportp)) continue;
            StlAddPortToPortMask(portmask, i); 
        }     
        *allPorts = 1;   
        return VSTATUS_OK;
    }    

	// If neighbor is not a switch, disable telemetry for this port
	if (neighborSwitchp->nodeInfo.NodeType != NI_TYPE_SWITCH) {
		if (sm_config.hierarchicalFTreeRouting.debug > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_LOW) {
			IB_LOG_INFINI_INFO_FMT(__func__, "HFI connected to switch %s port %d"FMT_PN". Telemetry disabled.",
				sm_nodeDescString(nodep), pPort->index, sm_GetLogPortName(pPort));
		}
		sm_disable_port_telemetry(topop, nodep, portIndex, tec, teb, portmask, pie);
		StlAddPortToPortMask(portmask, portIndex);
		return VSTATUS_OK;
	}

	// Per-port telemetry configuration based on switch type
    if (topop->maxTier == 3) {
        if ((ftSwp->groupType == GROUP_TYPE_EDGE) && (ftSwp->swType == GROUP_BIT_SW_TYP_EDGE)) { //tier 1 switches
            if (bitset_test(&ftSwp->switchp->upLinks, portIndex)) {
                // If multiple upward ISLs exist, between the Edge and Agg. switches,
                // add all upward ports of the Agg. switches to the downstream port enable mask.
                // And send it from the upward ports. Advertise the total congestion to the Agg. switches
                if (nodep->multipleUpwardIslExists) { // Tree topology with K==1: the Edge switches do not send telemetry 
                    int pIdx;
                    for (pIdx = bitset_find_first_one(&ftSwp->switchp->upLinks); pIdx > 0; 
                        pIdx = bitset_find_next_one(&ftSwp->switchp->upLinks, pIdx + 1)) {
                            sm_add_port_to_downstream_port_enable(tec, pIdx, STL_TELEM_SRC_SEL_COORD_1);
                    }
                    if ( sm_fattree_set_port_downstream_telemetry_csr(topop, nodep, pPort, tec, teb, 
                        STL_TELEM_SRC_SEL_COORD_1, bitset_nset(&ftSwp->switchp->upLinks)) != VSTATUS_OK) {
                        return VSTATUS_BAD;
                    }
                    if (sm_fattree_set_telemetry_port_info(nodep, pPort, STL_TELEM_SRC_SEL_COORD_1, pie) != VSTATUS_OK) {
                        return VSTATUS_BAD;
                    }
                }               
                // VL to TVL mapping and VL_R to TVL mapping is required for oport selection 
                // which is independent to the downstream telemetry distribution
                if ((sm_fattree_set_port_vl_to_tvl_map(topop, nodep, pPort, teb) != VSTATUS_OK) || 
                    (sm_fattree_set_port_vlr_to_tvl_map(topop, nodep, pPort, teb) != VSTATUS_OK)) {
                    return VSTATUS_BAD;
                }
                StlAddPortToPortMask(portmask, portIndex);
            } else {                
                sm_disable_port_telemetry(topop, nodep, portIndex, tec, teb, portmask, pie);
                StlAddPortToPortMask(portmask, portIndex); 
            }
        } else if ((ftSwp->groupType == GROUP_TYPE_CORE) && (ftSwp->swType == GROUP_BIT_SW_TYP_EDGE)) { 
            //tier 2 switches, a.k.a. Aggregator (Agg.) switches            
            if (bitset_test(&ftSwp->switchp->downLinks, portIndex)) {
                // Add all upward ports of Aggregator (Agg.) switches to downstream port enable mask. 
                // and send it from the downward ports. Advertise the total congestion to the 
                // Edge switches so they can select a less-congested Agg. 
                int pIdx;
                for (pIdx = bitset_find_first_one(&ftSwp->switchp->upLinks); pIdx > 0; 
                    pIdx = bitset_find_next_one(&ftSwp->switchp->upLinks, pIdx + 1)) {
                        sm_add_port_to_downstream_port_enable(tec, pIdx, STL_TELEM_SRC_SEL_COORD_1);
                }
                if ( sm_fattree_set_port_downstream_telemetry_csr(topop, nodep, pPort, tec, teb, 
                    STL_TELEM_SRC_SEL_COORD_1, bitset_nset(&ftSwp->switchp->upLinks)) != VSTATUS_OK) {
                    return VSTATUS_BAD;
                }
                if (sm_fattree_set_telemetry_port_info(nodep, pPort, STL_TELEM_SRC_SEL_COORD_1, pie) != VSTATUS_OK) {
                    return VSTATUS_BAD;
                }
                if ((sm_fattree_set_port_vl_to_tvl_map(topop, nodep, pPort, teb) != VSTATUS_OK) || 
                    (sm_fattree_set_port_vlr_to_tvl_map(topop, nodep, pPort, teb) != VSTATUS_OK)) {
                    return VSTATUS_BAD;
                }
                StlAddPortToPortMask(portmask, portIndex);
            } else if (bitset_test(&ftSwp->switchp->upLinks, portIndex)) {
                // Add all downward ports of Aggregator (Agg.) switches to the downstream port tenable mask. 
                // And send it from the upward ports. Advertise the total congestion to the Spine switches 
                // so they can select a less-congested Agg. 
                int pIdx;
                for (pIdx = bitset_find_first_one(&ftSwp->switchp->downLinks); pIdx > 0; 
                    pIdx = bitset_find_next_one(&ftSwp->switchp->downLinks, pIdx + 1)) {
                        sm_add_port_to_downstream_port_enable(tec, pIdx, STL_TELEM_SRC_SEL_COORD_2);
                }
                if ( sm_fattree_set_port_downstream_telemetry_csr(topop, nodep, pPort, tec, teb, 
                    STL_TELEM_SRC_SEL_COORD_2, bitset_nset(&ftSwp->switchp->downLinks)) != VSTATUS_OK) {
                    return VSTATUS_BAD;
                }
                if (sm_fattree_set_telemetry_port_info(nodep, pPort, STL_TELEM_SRC_SEL_COORD_2, pie) != VSTATUS_OK) {
                    return VSTATUS_BAD;
                }
                if ((sm_fattree_set_port_vl_to_tvl_map(topop, nodep, pPort, teb) != VSTATUS_OK) || 
                    (sm_fattree_set_port_vlr_to_tvl_map(topop, nodep, pPort, teb) != VSTATUS_OK)) {
                    return VSTATUS_BAD;
                }
                StlAddPortToPortMask(portmask, portIndex);
            } else { // potential hfis connected to tier 2 switches
                sm_disable_port_telemetry(topop, nodep, portIndex, tec, teb, portmask, pie);
                StlAddPortToPortMask(portmask, portIndex); 
            }
        } else if ((ftSwp->groupType == GROUP_TYPE_CORE) && (ftSwp->swType == GROUP_BIT_SW_TYP_AGG)) { 
            // ----------------------------tier 3 switches---------------------------------
            // add all ports of Spine switches to downstream port enable mask . They’re all downward ports, 
            // so advertise the total congestion 
            // to the next (lower) tier of switches so they can select a less-congested Spine.
            if (bitset_test(&ftSwp->switchp->downLinks, portIndex)) {
                int pIdx;
                for (pIdx = bitset_find_first_one(&ftSwp->switchp->downLinks); pIdx > 0; 
                    pIdx = bitset_find_next_one(&ftSwp->switchp->downLinks, pIdx + 1)) {
                        sm_add_port_to_downstream_port_enable(tec, pIdx, STL_TELEM_SRC_SEL_COORD_1);
                }
                if ( sm_fattree_set_port_downstream_telemetry_csr(topop, nodep, pPort, tec, teb, 
                    STL_TELEM_SRC_SEL_COORD_1, bitset_nset(&ftSwp->switchp->downLinks)) != VSTATUS_OK) {
                    return VSTATUS_BAD;
                }
                if (sm_fattree_set_telemetry_port_info(nodep, pPort, STL_TELEM_SRC_SEL_COORD_1, pie) != VSTATUS_OK) {
                    return VSTATUS_BAD;
                }
                if ((sm_fattree_set_port_vl_to_tvl_map(topop, nodep, pPort, teb) != VSTATUS_OK) || 
                    (sm_fattree_set_port_vlr_to_tvl_map(topop, nodep, pPort, teb) != VSTATUS_OK)) {
                    return VSTATUS_BAD;
                }
                StlAddPortToPortMask(portmask, portIndex);
            } else {
                sm_disable_port_telemetry(topop, nodep, portIndex, tec, teb, portmask, pie);
                StlAddPortToPortMask(portmask, portIndex); 
            }
        } else {
            IB_LOG_ERROR_FMT(__func__, "Telemetry configuration Failed. Invalid switch type %d on switch %s in Tier-3 hierarchical fat tree.",
                             ftSwp->swType, sm_nodeDescString(ftSwp->switchp));
            return VSTATUS_BAD;
        }
    } else if (topop->maxTier == 2) {
        if ((ftSwp->groupType == GROUP_TYPE_EDGE) && (ftSwp->swType == GROUP_BIT_SW_TYP_EDGE)) { //tier 1 switches
            if (bitset_test(&ftSwp->switchp->upLinks, portIndex)) {
                // If multiple upward ISLs exist, between the Edge and Agg. switches,
                // add all upward ports of the Agg. switches to the downstream port enable mask.
                // And send it from the upward ports. Advertise the total congestion to the Agg. switches
                if (nodep->multipleUpwardIslExists) { // Tree topology with K==1: the Edge switches do not send telemetry 
                    int pIdx;
                    for (pIdx = bitset_find_first_one(&ftSwp->switchp->upLinks); pIdx > 0; 
                        pIdx = bitset_find_next_one(&ftSwp->switchp->upLinks, pIdx + 1)) {
                            sm_add_port_to_downstream_port_enable(tec, pIdx, STL_TELEM_SRC_SEL_COORD_1);
                    }
                    if ( sm_fattree_set_port_downstream_telemetry_csr(topop, nodep, pPort, tec, teb, 
                        STL_TELEM_SRC_SEL_COORD_1, bitset_nset(&ftSwp->switchp->upLinks)) != VSTATUS_OK) {
                        return VSTATUS_BAD;
                    }
                    if (sm_fattree_set_telemetry_port_info(nodep, pPort, STL_TELEM_SRC_SEL_COORD_1, pie) != VSTATUS_OK) {
                        return VSTATUS_BAD;
                    }
                }               
                // VL to TVL mapping and VL_R to TVL mapping is required for oport selection 
                // which is independent to the downstream telemetry distribution
                if ((sm_fattree_set_port_vl_to_tvl_map(topop, nodep, pPort, teb) != VSTATUS_OK) || 
                    (sm_fattree_set_port_vlr_to_tvl_map(topop, nodep, pPort, teb) != VSTATUS_OK)) {
                    return VSTATUS_BAD;
                }
                StlAddPortToPortMask(portmask, portIndex);
            } else {                
                sm_disable_port_telemetry(topop, nodep, portIndex, tec, teb, portmask, pie);
                StlAddPortToPortMask(portmask, portIndex); 
            }
        } else if ((ftSwp->groupType == GROUP_TYPE_EDGE) && (ftSwp->swType == GROUP_BIT_SW_TYP_AGG)) { // tier 2 switches
            // add all ports of Spine switches to downstream port enable mask . They’re all downward ports, 
            // so advertise the total congestion 
            // to the next (lower) tier of switches so they can select a less-congested tier 2 switch.
            if (bitset_test(&ftSwp->switchp->downLinks, portIndex)) {
                int pIdx;
                for (pIdx = bitset_find_first_one(&ftSwp->switchp->downLinks); pIdx > 0; 
                    pIdx = bitset_find_next_one(&ftSwp->switchp->downLinks, pIdx + 1)) {
                        sm_add_port_to_downstream_port_enable(tec, pIdx, STL_TELEM_SRC_SEL_COORD_1);
                }
                if ( sm_fattree_set_port_downstream_telemetry_csr(topop, nodep, pPort, tec, teb, 
                    STL_TELEM_SRC_SEL_COORD_1, bitset_nset(&ftSwp->switchp->downLinks)) != VSTATUS_OK) {
                    return VSTATUS_BAD;
                }
                if (sm_fattree_set_telemetry_port_info(nodep, pPort, STL_TELEM_SRC_SEL_COORD_1, pie) != VSTATUS_OK) {
                    return VSTATUS_BAD;
                }
                if ((sm_fattree_set_port_vl_to_tvl_map(topop, nodep, pPort, teb) != VSTATUS_OK) || 
                    (sm_fattree_set_port_vlr_to_tvl_map(topop, nodep, pPort, teb) != VSTATUS_OK)) {
                    return VSTATUS_BAD;
                }
                StlAddPortToPortMask(portmask, portIndex);
            } else {
                sm_disable_port_telemetry(topop, nodep, portIndex, tec, teb, portmask, pie);
                StlAddPortToPortMask(portmask, portIndex); 
            }
        } else {
            IB_LOG_ERROR_FMT(__func__, "Telemetry configuration Failed. Invalid switch type %d on switch %s port %d"FMT_PN" in Tier-2 hierarchical fat tree.",
                             ftSwp->swType, sm_nodeDescString(ftSwp->switchp), portIndex, sm_GetLogPortName(pPort));
            return VSTATUS_BAD;
        }
    } else {
        IB_LOG_ERROR_FMT(__func__, "Telemetry configuration Failed. Invalid hierarchical fat tree tier count %d for switch %s port %d"FMT_PN".",
            topop->maxTier, sm_nodeDescString(ftSwp->switchp), portIndex, sm_GetLogPortName(pPort));
        return VSTATUS_BAD;
    }    


    if (sm_config.hierarchicalFTreeRouting.debug > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_LOW) {
        sm_dump_telemetry_exchange_csr(nodep, pPort, portmask, tec, teb);
    }
    return VSTATUS_OK;
}

static boolean _fill_stl_switch_congestion_exchange(Topology_t *topop, Node_t *nodep, uint8_t portIndex,
    STL_SWITCH_CONG_EXG_BLK *ceb, STL_PORTMASK *portMask, boolean *allPorts) 
{    
    int i, thresholdCap;
    Port_t 	*oportp = NULL;
    memset((void *)ceb, 0, sizeof(STL_SWITCH_CONG_EXG_BLK));

    if (sm_config.cong_exchange.enable == 0) {
        // set to 0. Need to send SMPs as SM might have restarted with
        // congestion exchange feature disabled with an active fabric.
        for (i = 1; i <= nodep->nodeInfo.NumPorts; i++) {
            oportp = sm_get_port(nodep, i);
		    if (!sm_valid_port(oportp)) continue;
            StlAddPortToPortMask(portMask, i); // set port mask for which ds portmap applies.
        }
        *allPorts = 1;
        return VSTATUS_OK;
    }

    HierarchicalFattreeTopology_t * hfTop = (HierarchicalFattreeTopology_t *)topop->routingModule->data;
    if (hfTop == NULL) {
        IB_LOG_ERROR_FMT(__func__, 
            "Hierarchical fattree topology data is null for switch %s. Can not generate congestion exchange configuration!!!!",
            sm_nodeDescString(nodep));
        return VSTATUS_BAD;
    }

    FattreeSwitch_t * ftSwp = (FattreeSwitch_t *)nodep->routingData;
    if (ftSwp == NULL) {
        IB_LOG_ERROR_FMT(__func__, 
            "Hierarchical fattree switch routing data is null for switch %s. Can not generate congestion exchange configuration!!!!", 
            sm_nodeDescString(nodep));
        return VSTATUS_BAD;
    }

    Port_t * pPort = sm_find_port(topop, ftSwp->switchp->index, portIndex);
    if (!pPort) {
        IB_LOG_ERROR_FMT(__func__, "Congestion exchange configuration Failed. Port %d on switch %s is null.", 
            portIndex, sm_nodeDescString(ftSwp->switchp));
        return VSTATUS_BAD;
    }
    Node_t* neighbor = sm_find_node(topop, pPort->nodeno);
	if ((!neighbor) || (neighbor->nodeInfo.NodeType != NI_TYPE_SWITCH)) {
		IB_LOG_INFINI_INFO_FMT(__func__, "HFI connected switch %s port %d"FMT_PN". Congestion exchange disabled.",
            sm_nodeDescString(nodep), pPort->index, sm_GetLogPortName(pPort));
        // all CSRs are 0 by memset to 0.
        StlAddPortToPortMask(portMask, portIndex);
        return VSTATUS_OK;
	}


    sm_process_switch_upward_ISL_count(topop, ftSwp->switchp);

    // Switch and port based classification is not necessary at this moment. 
    // However, this can be used in future if different congestion thresholds are used for 
    // different tier switches and ports.
    if (topop->maxTier == 3) {
        if ((ftSwp->groupType == GROUP_TYPE_EDGE) && (ftSwp->swType == GROUP_BIT_SW_TYP_EDGE)) {
            if (sm_set_port_local_remote_congestion_telemetry_csr(topop, nodep, pPort, ceb) != VSTATUS_OK) {
                return VSTATUS_BAD;
            }            
        } else if ((ftSwp->groupType == GROUP_TYPE_CORE) && (ftSwp->swType == GROUP_BIT_SW_TYP_EDGE)) {
            if (sm_set_port_local_remote_congestion_telemetry_csr(topop, nodep, pPort, ceb) != VSTATUS_OK) {
                return VSTATUS_BAD;
            }
        } else if ((ftSwp->groupType == GROUP_TYPE_CORE) && (ftSwp->swType == GROUP_BIT_SW_TYP_AGG)) {
            if (sm_set_port_local_remote_congestion_telemetry_csr(topop, nodep, pPort, ceb) != VSTATUS_OK) {
                return VSTATUS_BAD;
            }
        }
    } else if (topop->maxTier == 2) {
        if ((ftSwp->groupType == GROUP_TYPE_EDGE) && (ftSwp->swType == GROUP_BIT_SW_TYP_EDGE)) {
            if (sm_set_port_local_remote_congestion_telemetry_csr(topop, nodep, pPort, ceb) != VSTATUS_OK) {
                return VSTATUS_BAD;
            }
        } else if ((ftSwp->groupType == GROUP_TYPE_EDGE) && (ftSwp->swType == GROUP_BIT_SW_TYP_AGG)) {
            if (sm_set_port_local_remote_congestion_telemetry_csr(topop, nodep, pPort, ceb) != VSTATUS_OK) {
                return VSTATUS_BAD;
            }
        }
    } else {
        IB_LOG_ERROR_FMT(__func__, "Congestion exchange configuration Failed. \
            Invalid hierarchical fat tree tier count %d for switch %s port %d"FMT_PN".",
                         topop->maxTier, sm_nodeDescString(ftSwp->switchp), portIndex, sm_GetLogPortName(pPort));
        return VSTATUS_BAD;
    }

    
    StlAddPortToPortMask(portMask, portIndex); // Portmask part is Applicable for all ports. 
                                               // For the ports which not matches with the above conditions,
                                               // the congestion exchange CSRs are set to 0 by memset to 0.


    if (sm_config.hierarchicalFTreeRouting.debug > SM_HIERARCHICAL_FATTREE_DEBUG_LEVEL_LOW) {
        IB_LOG_INFINI_INFO_FMT(__func__, "Congestion exchange configuration for switch %s port %d"FMT_PN" is following:",
            sm_nodeDescString(ftSwp->switchp), portIndex, sm_GetLogPortName(pPort));
            sm_dump_congestion_exchange_csr(nodep, pPort, portMask, ceb);
    }
    return VSTATUS_OK;
}

//=================== Hierarchical fattree topology telemetry related functions end ========================================================

//=================== HFT generation related functions ends  ========================================================

static Status_t _make_ftroutebygroup(RoutingModule_t * rm)
{
    rm->name = "ftroutebygroup";
    rm->funcs.process_xml_config = _process_xml_config;
    rm->funcs.routing_mode = sm_routing_func_routing_mode_hierarchical;
    rm->funcs.pre_process_discovery = _pre_process_discovery; 
    rm->funcs.discover_node = _discover_node;
    rm->funcs.discover_node_port = sm_routing_func_discover_node_port_noop;
    rm->funcs.post_process_discovery = sm_routing_func_fattree_post_process_discovery;
    rm->funcs.get_hierarchical_lid = sm_routing_func_fattree_get_hierarchical_lid;
    rm->funcs.get_hierarchical_selects = _get_hierarchical_selects;
    rm->funcs.override_in_use = sm_routing_func_false; //external implementation in Esm/ib/src/smi/sm/sm_routing_funcs.c
    rm->funcs.fill_stl_switch_telemetry_exchange = _fill_stl_switch_telemetry_exchange; 
    rm->funcs.fill_stl_switch_congestion_exchange = _fill_stl_switch_congestion_exchange;
    rm->funcs.requires_dr = _requires_dr;
    rm->funcs.copy_routing = sm_routing_func_copy_routing_hfts; // External and default routing function.
    rm->funcs.setup_xft = _setup_xft;                           
    rm->funcs.init_scvl_maps = _init_scvl_maps;
    rm->funcs.init_switch_routing = _init_switch_hfts;
    rm->funcs.write_minimal_routes = sm_routing_func_write_minimal_hft_blocks; // External Implementation in Esm/ib/src/smi/sm/sm_utility_hft.c
    rm->funcs.write_full_routes_LR = _write_full_hfts_LR;       // External Implementation in Esm/ib/src/smi/sm/sm_utility_hft.c
    rm->funcs.route_old_switch = _route_old_switch;              /// External Implementation in Esm/ib/src/smi/sm/sm_routing.c
    rm->funcs.handle_fabric_change = _handle_fabric_change;
    rm->funcs.delete_node = _delete_node;
    rm->release = _release;
    rm->copy = _copy;
    rm->funcs.init_switches_personalities = sm_routing_func_fattree_init_switches_personalities;
    return VSTATUS_OK;
}

Status_t sm_ftroutebygroup_init(void)
{
    Status_t s;
    
    s = sm_routing_addModuleFac("ftroutebygroup", _make_ftroutebygroup);
    return s;
}


