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
#include "ib_types.h"
#include "sm_l.h"


extern int rebalanceGoodSweep;

Status_t sm_shortestpath_make_routing_module(RoutingModule_t * rm);

//===========================================================================//
// Downstream portenable bitmap for Congestion Exchange
// If allPorts is set, the same downstream portenable bitmap is valid for all switch ports in portmask.
//
static boolean
_fill_stl_downstream_portmap(Topology_t *topop, Node_t *nodep, uint8_t portIndex, STL_PORTMASK *dsportmap, STL_PORTMASK *portmask, boolean *allPorts)
{
	int 	i;
	int 	downstreamInUse = 0;
	Port_t 	*inportp = NULL;
	Port_t 	*oportp = NULL;
	Node_t  *nnodep = NULL;

	if (!sm_config.cong_exchange.downstream_enable) {
		return sm_routing_func_fill_stl_downstream_portmap(topop, nodep, portIndex, dsportmap, portmask, allPorts);
	}

	*allPorts = 0;
	memset((void*)dsportmap, 0, sizeof(STL_PORTMASK) * STL_MAX_PORTMASK);
	memset((void*)portmask, 0, sizeof(STL_PORTMASK) * STL_MAX_PORTMASK);

	// check switch tier (fattree):
	// if top tier: disable downstream ports
	// if middle tier:	for uplinks: disable
	// 					for downlinks: all uplink ports are downstream
	// if lowest tier (edge): all uplink ports are downstream
	if (nodep->tier == topop->maxTier) {
		*allPorts = 1;
		for (i = 1; i <= nodep->nodeInfo.NumPorts; i++) {
			oportp = sm_get_port(nodep, i);
			if (!sm_valid_port(oportp)) continue;
			StlAddPortToPortMask(portmask, i); // set port mask for which dsportmap applies.
		}
	}
	else {
		inportp = sm_get_port(nodep, portIndex);
		if (sm_valid_port(inportp)) {
			if (inportp->portData->uplink) { // in port is uplink, select no downlink ports.
				for (i = 1; i <= nodep->nodeInfo.NumPorts; i++) {
					oportp = sm_get_port(nodep, i);
					if (!sm_valid_port(oportp)) continue;

					if (oportp->portData->uplink) {
						StlAddPortToPortMask(portmask, i); // set port mask for which dsportmap applies.
					}
				}
				*allPorts = 1;
			}
			else if (inportp->portData->downlink) { // in port is downlink, select all uplink ports.
				for (i = 1; i <= nodep->nodeInfo.NumPorts; i++) {
					oportp = sm_get_port(nodep, i);
					if (!sm_valid_port(oportp)) continue;

					if (oportp->portData->uplink) { // select all uplink ports.

						// Verify Neighbor Supports CongExch before adding to Downstream
						nnodep = sm_find_node(topop, oportp->nodeno);
						if (nnodep && nnodep->nodeInfo.NodeType == NI_TYPE_SWITCH &&
							nnodep->switchInfo.CapabilityMask.s.IsCongestionExchangeSupported) {
							StlAddPortToPortMask(dsportmap, i);
							downstreamInUse = 1;
						}

					} else {
						StlAddPortToPortMask(portmask, i); // set port mask for which dsportmap applies.
					}
				}
				*allPorts = 1;
			}
			else {
				if (sm_config.cong_exchange.debug) {
					IB_LOG_INFINI_INFO_FMT(__func__, "Switch %s "FMT_STL_PORT" is neither up/down link.",
						sm_nodeDescString(nodep), STL_PORT_PRINTARGS(inportp));
				}
			}
		}
	}

	if (sm_config.cong_exchange.debug) {
		char	ports[80];
		char	dsports[80];
		FormatStlPortMask(ports, portmask, nodep->nodeInfo.NumPorts, 80);
		FormatStlPortMask(dsports, dsportmap, nodep->nodeInfo.NumPorts, 80);

		IB_LOG_INFINI_INFO_FMT(__func__, "Switch %s port %d"FMT_PN": allPorts:%d %s downstream %s",
			sm_nodeDescString(nodep), portIndex, sm_GetLogPortName(inportp), (int)*allPorts, ports, dsports);
		IB_LOG_INFINI_INFO_FMT(__func__, "tier %d [minTier:%d, maxTier:%d]", nodep->tier, topop->minTier, topop->maxTier);
	}
	return downstreamInUse;
}

static boolean
_fill_stl_switch_telemetry_exchange(Topology_t *topop, Node_t *nodep, uint8_t portIndex, STL_SWITCH_TELEM_EXG_CONFIG *tec, 
		STL_SWITCH_TELEM_EXG_TX_PORT_BLK *teb, STL_PORTMASK *portmask, boolean *allPorts,
		STL_PORT_INFO_EXTENSION *pie)
{
	int i;
	Port_t 	*oportp = NULL;
	if (nodep == NULL || tec == NULL || teb == NULL) {
		IB_LOG_ERROR_FMT(__func__, "Invalid parameter pointer");
		return 1;
	}
	memset((void*)portmask, 0, sizeof(STL_PORTMASK) * STL_MAX_PORTMASK);
	memset((void*)teb, 0, sizeof(STL_SWITCH_TELEM_EXG_TX_PORT_BLK));

	if (nodep->nodeInfo.NodeType != NI_TYPE_SWITCH) {
		IB_LOG_ERROR_FMT(__func__, "Node %s is not a switch", sm_nodeDescString(nodep));
		return 1;
	}	

	Port_t * pPort = sm_find_port(topop, nodep->index, portIndex);
    if (!pPort) {
        IB_LOG_ERROR_FMT(__func__, "Telemetry configuration Failed. Port %d on switch %s is null.", 
            portIndex, sm_nodeDescString(nodep));
        return VSTATUS_BAD;
    }

	Node_t* neighbor = sm_find_node(topop, pPort->nodeno);
	if (!neighbor) {
		if (sm_config.ftreeRouting.debug) {
			IB_LOG_INFINI_INFO_FMT(__func__, "No neighbor found for switch %s "FMT_STL_PORT". Telemetry disabled.",
				sm_nodeDescString(nodep), STL_PORT_PRINTARGS(pPort));
		}
        sm_disable_port_telemetry(topop, nodep, portIndex, tec, teb, portmask, pie);
		StlAddPortToPortMask(portmask, portIndex);
        return VSTATUS_OK;
	}

	if (sm_config.telem_exchange.enable == 0) {
        IB_LOG_INFINI_INFO_FMT(__func__, "Telemetry configuration is disabled for switch %s "FMT_STL_PORT".",
            sm_nodeDescString(nodep), STL_PORT_PRINTARGS(pPort));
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
	if (neighbor->nodeInfo.NodeType != NI_TYPE_SWITCH) {
		if (sm_config.ftreeRouting.debug) {
			IB_LOG_INFINI_INFO_FMT(__func__, "HFI connected switch %s "FMT_STL_PORT". Telemetry disabled.",
				sm_nodeDescString(nodep), STL_PORT_PRINTARGS(pPort));
		}
		sm_disable_port_telemetry(topop, nodep, portIndex, tec, teb, portmask, pie);
		StlAddPortToPortMask(portmask, portIndex);
		return VSTATUS_OK;
    }

	// Per-port telemetry configuration based on switch type
    if ((nodep->connectedHfiCount != 0) && (nodep->connectedHfiCount == bitset_nset(&nodep->downLinks))) {
        // Edge switch
        if (bitset_test(&nodep->upLinks, portIndex)) {
            // If multiple upward ISLs exist, between the Edge and Agg. switches,
            // add all upward ports of the Agg. switches to the downstream port enable mask.
            // And send it from the upward ports. Advertise the total congestion to the Agg. switches
            if (nodep->multipleUpwardIslExists) { // Tree topology with K==1: the Edge switches do not send telemetry
                int pIdx;
                for (pIdx = bitset_find_first_one(&nodep->upLinks); pIdx > 0;
                     pIdx = bitset_find_next_one(&nodep->upLinks, pIdx + 1)) {
                    sm_add_port_to_downstream_port_enable(tec, pIdx, STL_TELEM_SRC_SEL_COORD_1);
                }
                if (sm_fattree_set_port_downstream_telemetry_csr(topop, nodep, pPort, tec, teb,
                                                              STL_TELEM_SRC_SEL_COORD_1, bitset_nset(&nodep->upLinks)) != VSTATUS_OK) {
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
    } else if ((bitset_nset(&nodep->downLinks) > 0) && (bitset_nset(&nodep->upLinks) == 0)) {
        // Top tier switch
        if (bitset_test(&nodep->downLinks, portIndex)) {
            int pIdx;
            for (pIdx = bitset_find_first_one(&nodep->downLinks); pIdx > 0;
                 pIdx = bitset_find_next_one(&nodep->downLinks, pIdx + 1)) {
                sm_add_port_to_downstream_port_enable(tec, pIdx, STL_TELEM_SRC_SEL_COORD_1);
            }
            if (sm_fattree_set_port_downstream_telemetry_csr(topop, nodep, pPort, tec, teb,
                                                          STL_TELEM_SRC_SEL_COORD_1, bitset_nset(&nodep->downLinks)) != VSTATUS_OK) {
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
    } else if ((bitset_nset(&nodep->downLinks) != 0) && (bitset_nset(&nodep->upLinks) != 0) &&
               (bitset_nset(&nodep->downLinks) - nodep->connectedHfiCount > 0)) {
        // mid tier switch, a.k.a. Aggregator (Agg.) switches
        if (bitset_test(&nodep->downLinks, portIndex)) {
            // Add all upward ports of Aggregator (Agg.) switches to downstream port enable mask.
            // and send it from the downward ports. Advertise the total congestion to the
            // Edge switches so they can select a less-congested Agg.
            int pIdx;
            for (pIdx = bitset_find_first_one(&nodep->upLinks); pIdx > 0;
                 pIdx = bitset_find_next_one(&nodep->upLinks, pIdx + 1)) {
                sm_add_port_to_downstream_port_enable(tec, pIdx, STL_TELEM_SRC_SEL_COORD_1);
            }
            if (sm_fattree_set_port_downstream_telemetry_csr(topop, nodep, pPort, tec, teb,
                                                          STL_TELEM_SRC_SEL_COORD_1, bitset_nset(&nodep->upLinks)) != VSTATUS_OK) {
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
        } else if (bitset_test(&nodep->upLinks, portIndex)) {
            // Add all downward ports of Aggregator (Agg.) switches to the downstream port tenable mask.
            // And send it from the upward ports. Advertise the total congestion to the Spine switches
            // so they can select a less-congested Agg.
            int pIdx;
            for (pIdx = bitset_find_first_one(&nodep->downLinks); pIdx > 0;
                 pIdx = bitset_find_next_one(&nodep->downLinks, pIdx + 1)) {
                sm_add_port_to_downstream_port_enable(tec, pIdx, STL_TELEM_SRC_SEL_COORD_2);
            }
            if (sm_fattree_set_port_downstream_telemetry_csr(topop, nodep, pPort, tec, teb,
                                                          STL_TELEM_SRC_SEL_COORD_2, bitset_nset(&nodep->downLinks)) != VSTATUS_OK) {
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
    } else {
		// Unknown switch personality
		IB_LOG_ERROR_FMT(__func__, "Fattree topology: Unknown switch personality for switch %s "FMT_STL_PORT". Telemetry disabled.",
			sm_nodeDescString(nodep), STL_PORT_PRINTARGS(pPort));
		sm_disable_port_telemetry(topop, nodep, portIndex, tec, teb, portmask, pie);
		StlAddPortToPortMask(portmask, portIndex);
		return VSTATUS_BAD;
	}

	if (sm_config.ftreeRouting.debug) {
        sm_dump_telemetry_exchange_csr(nodep, pPort, portmask, tec, teb);
    }
    return VSTATUS_OK;
}

static boolean _fill_stl_switch_congestion_exchange(Topology_t *topop, Node_t *nodep, uint8_t portIndex,
    STL_SWITCH_CONG_EXG_BLK *ceb, STL_PORTMASK *portMask, boolean *allPorts) 
{
	Port_t 	*oportp = NULL;
	Port_t 	*pPort = NULL;
	int i;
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

	pPort = sm_find_port(topop, nodep->index, portIndex);
    if (!pPort) {
        IB_LOG_ERROR_FMT(__func__, "Congestion exchange configuration Failed. Port %d on switch %s is null.", 
            portIndex, sm_nodeDescString(nodep));
        return VSTATUS_BAD;
    }

    Node_t* neighbor = sm_find_node(topop, pPort->nodeno);
	if ((!neighbor) || (neighbor->nodeInfo.NodeType != NI_TYPE_SWITCH)) {
		IB_LOG_INFINI_INFO_FMT(__func__, "HFI connected switch %s "FMT_STL_PORT". Congestion exchange disabled.",
            sm_nodeDescString(nodep), STL_PORT_PRINTARGS(pPort));
        // all CSRs are 0 by memset to 0.
        StlAddPortToPortMask(portMask, portIndex);
        return VSTATUS_OK;
	}

	sm_process_switch_upward_ISL_count(topop, nodep);

	// For the upward ports congestion exchange is always required. 
	// For the downward ports, if the fattree is built in a pod style fat tree, 
	// then congestion exchange is not required. On such case, one or more downward 
	// links can exists between a pair of switches. If only one downward link exists,
	// congestion computation does not impact the oport selection. 
	// However, if the fat tree is built in a
	// shuffle exchange style, then congestion exchange is required in the downward direction.
	if (sm_set_port_local_remote_congestion_telemetry_csr(topop, nodep, pPort, ceb) != VSTATUS_OK) {
		return VSTATUS_BAD;
	}
	StlAddPortToPortMask(portMask, portIndex);

	
	if (sm_config.ftreeRouting.debug) {
        IB_LOG_INFINI_INFO_FMT(__func__, "Congestion exchange configuration for switch %s port %d"FMT_PN" is following:",
            sm_nodeDescString(nodep), portIndex, sm_GetLogPortName(pPort));
            sm_dump_congestion_exchange_csr(nodep, pPort, portMask, ceb);
    }
	return VSTATUS_OK;
}

static boolean
_do_spine_check(Topology_t *topop, Node_t *switchp)
{
	return sm_config.spine_first_routing;
}

static __inline__ void
incr_lids_routed(Topology_t *topop, Node_t *switchp, int port)
{

	Port_t *swPortp;
	Node_t *nextSwp;

	if (sm_valid_port((swPortp = sm_get_port(switchp, port))) &&
						swPortp->state >= IB_PORT_INIT) {
		nextSwp = sm_find_node(topop, swPortp->nodeno);
		if (nextSwp) {
			nextSwp->numLidsRouted++;
		}
		swPortp->portData->lidsRouted++;
	}
}

static int
_compare_sysguids_then_guids(const void * arg1, const void * arg2)
{
	SwitchportToNextGuid_t * sport1 = (SwitchportToNextGuid_t *)arg1;
	SwitchportToNextGuid_t * sport2 = (SwitchportToNextGuid_t *)arg2;

	if (sport1->sysGuid < sport2->sysGuid)
		return -1;
	else if (sport1->sysGuid > sport2->sysGuid)
		return 1;
	else if (sport1->guid < sport2->guid)
		return -1;
	else if (sport1->guid > sport2->guid)
		return 1;
	else
		return 0;
}

static int
_get_port_group(Topology_t *topop, Node_t *switchp, Node_t *nodep, uint8_t *portnos)
{
	int i, j;
	int end_port = 0;
#ifdef __VXWORKS__
	SwitchportToNextGuid_t *ordered_ports = (SwitchportToNextGuid_t *)topop->pad;
	memset(ordered_ports, 0, sizeof(SwitchportToNextGuid_t) * switchp->nodeInfo.NumPorts);
#else
	SwitchportToNextGuid_t ordered_ports[MAX_STL_PORTS] = {{0}};
#endif /* __VXWORKS__ */


	IB_ENTER(__func__, switchp, nodep, 0, 0);

	memset((void*)portnos, 0xff, sizeof(uint8_t)*128);

	if (nodep->nodeInfo.NodeType != NI_TYPE_SWITCH) {
		IB_EXIT(__func__, VSTATUS_OK);
		return 0;
	}

	i = switchp->swIdx;
	j = nodep->swIdx;

	if (j == i) {
		IB_EXIT(__func__, VSTATUS_OK);
		return 0;
	}

	end_port =  topop->routingModule->funcs.select_ports(topop, switchp, j, ordered_ports, 0);

	qsort(ordered_ports, end_port, sizeof(SwitchportToNextGuid_t), _compare_sysguids_then_guids);

	for (i=0; i<end_port; i++) {
		portnos[i] = ordered_ports[i].portp->index;
	}

	if (portnos[0] == 0xff && smDebugPerf) {
		IB_LOG_INFINI_INFO_FMT(__func__, "Failed to get portGroup from switch %s to switch %s",
		       sm_nodeDescString(switchp), sm_nodeDescString(nodep));
	}

	IB_EXIT(__func__, VSTATUS_OK);
	return end_port;
}

static Status_t
_calculate_balanced_lfts(Topology_t *topop)
{
	Node_t *nodep, *switchp, *toSwitchp;
	Port_t *portp, *swPortp, *toSwitchPortp;
	Status_t status;
	uint8_t portGroup[128];
	int upDestCount = 0;
	int downDestCount = 0;
	STL_LID currentLid;
	int numPorts, t, i, ioffset;
	int r, routingIterations;
	uint64_t sTime, eTime;
	int ht, hfiTierEnd=0;
	int isUp = 1;

	if (smDebugPerf) {
		vs_time_get(&sTime);
		if (sm_config.ftreeRouting.debug) {
			IB_LOG_INFINI_INFO0("_calculate_balanced_lfts:entry");
		}
	}

	// If we can't guarantee that all HFIs/FIs are on the same tier,
	// balancing the LFTs is more complicated.
	if (!sm_config.ftreeRouting.fis_on_same_tier) {
		hfiTierEnd = sm_config.ftreeRouting.tierCount-1;
	}

	for_all_switch_nodes(topop, switchp) {
		if (!Is_Switch_Queued(topop, switchp)) continue;

		status = sm_Node_init_lft(switchp, NULL);
		if (status != VSTATUS_OK) {
			IB_LOG_ERROR_FMT(__func__, "Failed to allocate space for LFT.");
			return status;
		}

		// Initialize port group top prior to setting up groups.
		switchp->switchInfo.PortGroupTop = 0;
	}

	// if route last is indicated, balance over those HFIs on a second pass
	routingIterations = (strlen(sm_config.ftreeRouting.routeLast.member) == 0) ? 1 : 2;

	for (r=0; r<routingIterations; ++r) {
		for (t=0; t<sm_config.ftreeRouting.tierCount; ++t) {
			for_all_tier_switches(topop, switchp, t) {
				upDestCount = downDestCount = 0;

				// hfiTierEnd will be set to zero when config indicates all
				// HFIs are on same the same tier.  If not, we need to visit
				// all tiers since HFIs may be attached anywhere.
				for (ht=0; ht<=hfiTierEnd; ht++) {
					// Iterate over all switches on the FI/HFI tier.
					for_all_tier_switches(topop, toSwitchp, ht) {
						// If this switch has no FI/HFIs, skip it.
						if (!toSwitchp->edgeSwitch) continue;

						if ((r==1) && !toSwitchp->skipBalance) {
							// Second pass, done with this switch's attached HFIs.
							continue;
						}

						if (switchp == toSwitchp) {
							// handle direct attach - build LFT entries for
							// FI/HFIs attached to this switch.
							numPorts = 0;
						} else {
							// get a list of valid egress parts from switchp to toSwitchp.
							// sort by system guid, then guid
							numPorts = topop->routingModule->funcs.get_port_group(topop, switchp, toSwitchp, portGroup);

							if (!numPorts) continue;

							// portGroup will all be up or down per spine first routing.
							swPortp = sm_get_port(switchp, portGroup[0]);

							isUp = (swPortp && swPortp->portData->uplink);
						}

						int pi=0;
						for_all_physical_ports(toSwitchp, toSwitchPortp) {
							if (!sm_valid_port(toSwitchPortp) || toSwitchPortp->state <= IB_PORT_DOWN) continue;

							// If the node connected to this port isn't a FI or is
							// part of the skip balance list, skip to the next port.
							// It will be setup on second pass.
							nodep = sm_find_node(topop, toSwitchPortp->nodeno);
							if (!nodep) continue;
							if (nodep->nodeInfo.NodeType != NI_TYPE_CA) continue;
							if ((r==0) && nodep->skipBalance) {
								toSwitchp->skipBalance = 1;
								continue;
							}
							if ((r==1) && !nodep->skipBalance) {
								// Already programmed
								continue;
							}

							for_all_end_ports(nodep, portp) {
								if (!sm_valid_port(portp) || portp->state <= IB_PORT_DOWN) continue;

								i = 0;
								ioffset = 0;
								for_all_port_lids(portp, currentLid) {
									// Handle the case where switchp == toSwitchp.
									// In this case, the target LID(s) are directly
									// connected to the local switchp port.
									if (!numPorts) {
										switchp->lft[currentLid] =
											sm_routing_get_lft_port_entry(switchp, currentLid, portp->portno);
										continue;
									}

									if (sm_config.ftreeRouting.converge &&
										sm_config.ftreeRouting.tierCount == 3 && t == 1 && isUp && r == 0) {
										// Converge at top of tree - gives better dispersion down routing
										// for 3 tier fat tree for pairwise traffic.
										// Passthru/converge work well with compute traffic, fall back to
										// original fat tree algorithm for route last device group.
										switchp->lft[currentLid] =
											sm_routing_get_lft_port_entry(switchp, currentLid,
												portGroup[toSwitchp->tierIndex % numPorts]);

									} else if (sm_config.ftreeRouting.passthru && r == 0) {
										// Use passthru
										switchp->lft[currentLid] =
											sm_routing_get_lft_port_entry(switchp, currentLid,
												portGroup[(i+pi+(t*toSwitchp->tierIndex)) % numPorts]);

									} else if (isUp) {
										switchp->lft[currentLid] =
											sm_routing_get_lft_port_entry(switchp, currentLid,
												portGroup[(i+upDestCount + switchp->tierIndex*switchp->uplinkTrunkCnt) % numPorts]);

									} else {
										switchp->lft[currentLid] =
											sm_routing_get_lft_port_entry(switchp, currentLid,
												portGroup[(i+downDestCount + switchp->tierIndex) % numPorts]);
									}

									if (sm_config.ftreeRouting.debug)
										IB_LOG_INFINI_INFO_FMT(__func__, "Switch %s to %s lid 0x%x outport %d (of %d) tierIndex %d uplinkTrunk %d",
											sm_nodeDescString(switchp), sm_nodeDescString(nodep), currentLid,
											switchp->lft[currentLid], numPorts, switchp->tierIndex, switchp->uplinkTrunkCnt);

									incr_lids_routed(topop, switchp, switchp->lft[currentLid]);

									// Disperse lmc lids to different upstream switches
									if (isUp && (switchp->uplinkTrunkCnt > 1)) {
										i += switchp->uplinkTrunkCnt;
										if (((i-ioffset) % numPorts) == 0) {
											// When we have assigned an lmc lid to each trunk
											// and loop back to the first one, increment the
											// port index of the trunk so we don't use
											// the same port.
											i++;
											ioffset++;
										}
									} else {
										i++;
									}
								}
								if (!numPorts)
									continue;

								pi++;
								if (isUp) {
									upDestCount += 1;
								} else {
									downDestCount += 1;
								}
							}
						}
					}
				}
			}
		}
	}

	// Switch-to-Switch routes are very lightly used (management traffic
	// only) so we don't bother trying to balance them.
	for_all_switch_nodes(topop, switchp) {
		if (Is_Switch_Queued(topop, switchp)) {
			// Setup switch to switch routing
			for_all_switch_nodes(topop, nodep) {
				for_all_end_ports(nodep, portp) {
					if (!sm_valid_port(portp) || portp->state <= IB_PORT_DOWN) continue;
					topop->routingModule->funcs.setup_xft(topop, switchp, nodep, portp, portGroup);
					for_all_port_lids(portp, currentLid) {
						switchp->lft[currentLid] =
							sm_routing_get_lft_port_entry(switchp, currentLid,
								portGroup[currentLid - portp->portData->lid]);
					}
				}
				if (topop->routingModule->funcs.setup_pgs) {
					status = topop->routingModule->funcs.setup_pgs(topop, switchp, nodep);
				}
			}
		} else {
			// Switch may not be added to tier switch group when no FIs in down path.
			// If so, doesn't matter if it is balanced.
			if (sm_config.sm_debug_routing)
				IB_LOG_INFINI_INFO_FMT(__func__, "Switch %s is not queued", sm_nodeDescString(switchp));
			topop->routingModule->funcs.calculate_routes(sm_topop, switchp);
		}
	}

	if (smDebugPerf) {
		vs_time_get(&eTime);
		IB_LOG_INFINI_INFO("END; elapsed time(usecs)=", (int)(eTime-sTime));
	} else if (sm_config.ftreeRouting.debug) {
		IB_LOG_INFINI_INFO0("_calculate_balanced_lfts:exit");
	}

	return VSTATUS_OK;
}

static Status_t
_copy_balanced_lfts(Topology_t *topop)
{
	size_t		lftLength;
	Node_t		*switchp, *oldnodep;
	Port_t		*portp, *oldportp;
	Status_t	status=VSTATUS_OK;

	IB_ENTER(__func__, topop, 0, 0, 0);

	if (sm_config.ftreeRouting.debug) {
		IB_LOG_INFINI_INFO0("entry");
	}

	for_all_switch_nodes(topop, switchp) {
		oldnodep = switchp->old;
		if (!oldnodep) {
			oldnodep = sm_find_guid(&old_topology, switchp->nodeInfo.NodeGUID);
		}

		if (!oldnodep || !oldnodep->lft) {
			// Shouldn't get here
			if (sm_config.sm_debug_routing)
				IB_LOG_INFINI_INFO_FMT(__func__, "Full LFT for switch %s on old node checks",
								sm_nodeDescString(switchp));
			status = sm_setup_lft(topop, switchp);
			continue;
		}

		status = sm_Node_init_lft(switchp, &lftLength);
		if (status != VSTATUS_OK) {
			IB_LOG_ERROR_FMT(__func__, "Failed to allocate space for LFT.");
			return status;
		}

		switchp->numLidsRouted = oldnodep->numLidsRouted;

		// Don't copy the portgroups if the switch-switch linkage may have changed.
		// TBD - what if only a new HFI linked to switch.
		boolean copyPgs = (!switchp->initPorts.nset_m && bitset_equal(&switchp->activePorts, &oldnodep->activePorts));

		if (switchp->switchInfo.LinearFDBTop > oldnodep->switchInfo.LinearFDBTop) {
			memcpy((void *)switchp->lft, (void *)oldnodep->lft,
				sizeof(uint8_t) * (oldnodep->switchInfo.LinearFDBTop + 1));
		} else {
			memcpy((void *)switchp->lft, (void *)oldnodep->lft,
				sizeof(uint8_t) * (switchp->switchInfo.LinearFDBTop + 1));
		}

		if (copyPgs) {
			if (switchp->pgt && oldnodep->pgt) {
				memcpy((void *)switchp->pgt, (void *)oldnodep->pgt,
					sizeof(STL_PORTMASK)*(switchp->switchInfo.PortGroupCap));
				switchp->pgtLen = oldnodep->pgtLen;
			}
			if (oldnodep->pgft) {
				sm_Node_copy_pgft(switchp, oldnodep);
			}

			sm_Node_prune_portgroups(switchp);
		}

		if (sm_IsLftFgarEnable(switchp)) {
			/* Non-fatal: returning an error here aborts the LFT copy delta and forces
			 * a full LFT recalculation, which is worse than proceeding without HFTs.
			 * HFTs will be rebuilt on the next full sweep. */
			if (sm_copy_hfts(topop, switchp, oldnodep) != VSTATUS_OK)
				IB_LOG_WARN_FMT(__func__,
					"Failed to copy HFTs for switch %s (GUID "FMT_U64"), HFTs will be rebuilt",
					sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID);
		}

		for_all_ports(switchp, portp) {
			if (sm_valid_port(portp) && (portp->state > IB_PORT_DOWN)) {
				oldportp = sm_get_port(oldnodep, portp->index);
				if (oldportp && sm_valid_port(oldportp)) {
					portp->portData->lidsRouted = oldportp->portData->lidsRouted;
				}
			}
		}
	}

	return VSTATUS_OK;
}

static Status_t
_calculate_deltas_by_switch(Topology_t *topop)
{
	Node_t *nodep, *switchp, *toSwitchp;
	Port_t *portp, *swPortp, *toSwitchPortp;
	int curBlock = -1;
	uint8_t portGroup[128];
	int upDestCount = 0;
	int downDestCount = 0;
	STL_LID currentLid;
	int numPorts, t, i, ioffset;
	int r, routingIterations;
	int ht, hfiTierEnd=0;
	int isUp = 1;


	// If we can't guarantee that all HFIs/FIs are on the same tier,
	// balancing the LFTs is more complicated.
	if (!sm_config.ftreeRouting.fis_on_same_tier) {
		hfiTierEnd = sm_config.ftreeRouting.tierCount-1;
	}

	// if route last is indicated, balance over those HFIs on a second pass
	routingIterations = (strlen(sm_config.ftreeRouting.routeLast.member) == 0) ? 1 : 2;

	for (r=0; r<routingIterations; ++r) {
		for (t=0; t<sm_config.ftreeRouting.tierCount; ++t) {
			for_all_tier_switches(topop, switchp, t) {
				upDestCount = downDestCount = 0;

				// hfiTierEnd will be set to zero when config indicates all
				// HFIs are on same the same tier.  If not, we need to visit
				// all tiers since HFIs may be attached anywhere.
				for (ht=0; ht<=hfiTierEnd; ht++) {
					// Iterate over all switches on the FI/HFI tier.
					for_all_tier_switches(topop, toSwitchp, ht) {
						// passthru routes not effected by other switches
						if (sm_config.ftreeRouting.passthru && r==0 && !toSwitchp->deltasRequired) continue;

						// If this switch has no FI/HFIs, skip it.
						if (!toSwitchp->edgeSwitch) continue;

						if ((r==1) && !toSwitchp->skipBalance) {
							// Second pass, done with this switch's attached HFIs.
							continue;
						}

						if (switchp == toSwitchp) {
							// handle direct attach - build LFT entries for
							// FI/HFIs attached to this switch.
							numPorts = 0;
						} else {
							// get a list of valid egress parts from switchp to toSwitchp.
							// sort by system guid, then guid
							numPorts = topop->routingModule->funcs.get_port_group(topop, switchp, toSwitchp, portGroup);

							if (!numPorts) continue;

							// portGroup will all be up or down per spine first routing.
							swPortp = sm_get_port(switchp, portGroup[0]);

							isUp = (swPortp && swPortp->portData->uplink);
						}

						int pi=0;
						for_all_physical_ports(toSwitchp, toSwitchPortp) {
							if (!sm_valid_port(toSwitchPortp) || toSwitchPortp->state <= IB_PORT_DOWN) continue;

							// If the node connected to this port isn't a FI or is
							// part of the skip balance list, skip to the next port.
							// It will be setup on second pass.
							nodep = sm_find_node(topop, toSwitchPortp->nodeno);
							if (!nodep) continue;
							if (nodep->nodeInfo.NodeType != NI_TYPE_CA) continue;
							if ((r==0) && nodep->skipBalance) {
								toSwitchp->skipBalance = 1;
								continue;
							}
							if ((r==1) && !nodep->skipBalance) {
								// Already programmed
								continue;
							}

							for_all_end_ports(nodep, portp) {
								if (!sm_valid_port(portp) || portp->state <= IB_PORT_DOWN) continue;
								i = 0;
								ioffset = 0;
								for_all_port_lids(portp, currentLid) {
									// Handle the case where switchp == toSwitchp.
									// In this case, the target LID(s) are directly
									// connected to the local switchp port.
									if (!numPorts) {
										if(switchp->lft[currentLid] != toSwitchPortp->index) {
											switchp->lft[currentLid] =
												sm_routing_get_lft_port_entry(switchp, currentLid, portp->portno);
											curBlock = currentLid/LFTABLE_LIST_COUNT;
											if (!bitset_test(&topop->deltaLidBlocks, curBlock)) {
												if (sm_config.sm_debug_routing)
													IB_LOG_INFINI_INFO_FMT(__func__,
															"Setting curBlock %d due to ADD of lid 0x%x", curBlock, currentLid);
												bitset_set(&topop->deltaLidBlocks, curBlock);
											}
										}
										continue;
									}

									int newRoute = -1;
									if (sm_config.ftreeRouting.converge &&
										sm_config.ftreeRouting.tierCount == 3 && t == 1 && isUp && r == 0) {
										// Converge at top of tree - gives better dispersion down routing
										// for 3 tier fat tree for pairwise traffic.
										// Passthru/converge work well with compute traffic, fall back to
										// original fat tree algorithm for route last device group.
										newRoute = portGroup[toSwitchp->tierIndex % numPorts];

									} else if (sm_config.ftreeRouting.passthru && r == 0) {
										// Use passthru
										newRoute = portGroup[(i+pi+(t*toSwitchp->tierIndex)) % numPorts];

									} else if (isUp) {
										newRoute = portGroup[(i+upDestCount + switchp->tierIndex*switchp->uplinkTrunkCnt) % numPorts];

									} else {
										newRoute = portGroup[(i+downDestCount + switchp->tierIndex) % numPorts];
									}

									if (toSwitchp->deltasRequired && (switchp->lft[currentLid] != newRoute)) {
										// only update routes where new endnode is present
										switchp->lft[currentLid] =
											sm_routing_get_lft_port_entry(switchp, currentLid, newRoute);

										curBlock = currentLid/LFTABLE_LIST_COUNT;
										if (!bitset_test(&topop->deltaLidBlocks, curBlock)) {
											if (sm_config.sm_debug_routing)
												IB_LOG_INFINI_INFO_FMT(__func__,
													"Setting curBlock %d due to ADD of lid 0x%x", curBlock, currentLid);
											bitset_set(&topop->deltaLidBlocks, curBlock);
										}

										if (sm_config.ftreeRouting.debug)
											IB_LOG_INFINI_INFO_FMT(__func__, "Switch %s to %s lid 0x%x outport %d (of %d) tierIndex %d uplinkTrunk %d",
												sm_nodeDescString(switchp), sm_nodeDescString(nodep), currentLid,
												switchp->lft[currentLid], numPorts, switchp->tierIndex, switchp->uplinkTrunkCnt);

										incr_lids_routed(topop, switchp, switchp->lft[currentLid]);
									} else {
										// skip remaining lmc lids
										break;
									}

									// Disperse lmc lids to different upstream switches
									if (isUp && (switchp->uplinkTrunkCnt > 1)) {
										i += switchp->uplinkTrunkCnt;
										if (((i-ioffset) % numPorts) == 0) {
											// When we have assigned an lmc lid to each trunk
											// and loop back to the first one, increment the
											// port index of the trunk so we don't use
											// the same port.
											i++;
											ioffset++;
										}
									} else {
										i++;
									}
								}
								if (!numPorts)
									continue;

								pi++;
								if (isUp) {
									upDestCount += 1;
								} else {
									downDestCount += 1;
								}
							}
						}
					}
				}
			}
		}
	}

	return VSTATUS_OK;
}

static Status_t
_calculate_balanced_lft_deltas(Topology_t *topop)
{
	STL_LID		lid;
	int			curBlock;
	Node_t		*switchp, *nodep;
	Port_t		*portp;
	uint8_t		xftPorts[128];
	STL_LID		curLid;
	int			deltasRequired=0;

	IB_ENTER(__func__, topop, 0, 0, 0);

	if (smDebugPerf || sm_config.ftreeRouting.debug) {
		IB_LOG_INFINI_INFO0("entry");
	}

	_copy_balanced_lfts(topop);

	curBlock = -1;

	for (lid=0; lid <= topop->maxLid; ++lid) {
		nodep = lidmap[lid].newNodep;
		portp = lidmap[lid].newPortp;

		// Handle the case where an HFI has disappeared from the fabric.
		if (!nodep &&
			lidmap[lid].oldNodep &&
			lidmap[lid].oldNodep->nodeInfo.NodeType == NI_TYPE_CA) {

			// Remove the HFI from all LFTs.
			for_all_switch_nodes(topop, switchp) {
				switchp->lft[lid] = 0xff;
				if (curBlock != lid/LFTABLE_LIST_COUNT) {
					// Set lft block num
					curBlock = lid/LFTABLE_LIST_COUNT;
					if (sm_config.sm_debug_routing && !bitset_test(&topop->deltaLidBlocks, curBlock))
						IB_LOG_INFINI_INFO_FMT(__func__,
							"Setting curBlock %d due to delete of lid 0x%x", curBlock, lid);

					bitset_set(&topop->deltaLidBlocks, curBlock);
				}
			}
			continue;
		}

		// If Node (switch or HFI) has left the fabric, skip it.
		if (!nodep) continue;
		if (!sm_valid_port(portp)) continue;
		if (portp->state < IB_PORT_INIT) continue;

		// Base lid?
		if (lid != portp->portData->lid) continue;
		if (!bitset_test(&new_endnodesInUse, nodep->index)) continue;

		Node_t* neighborSwitchp = sm_find_node(topop, portp->nodeno);
		if (neighborSwitchp) {
			// will rebalance routes for endpoint on this switch
			neighborSwitchp->deltasRequired = 1;
			deltasRequired = 1;
			continue;
		}

		// This is a new node. Add it to the list of LFT records that have to be sent.
		for_all_port_lids(portp, curLid) {
			if (curBlock != curLid/LFTABLE_LIST_COUNT) {
				// Set lft block num
				curBlock = curLid/LFTABLE_LIST_COUNT;
				if (sm_config.sm_debug_routing && !bitset_test(&topop->deltaLidBlocks, curBlock))
					IB_LOG_INFINI_INFO_FMT(__func__,
						"Setting curBlock %d due to ADD of lid 0x%x", curBlock, curLid);
				bitset_set(&topop->deltaLidBlocks, curBlock);
			}
		}

		// Add the node to all switch LFTs.
		for_all_switch_nodes(topop, switchp) {
			topop->routingModule->funcs.setup_xft(topop, switchp, nodep, portp, xftPorts);
			for_all_port_lids(portp, curLid) {
				switchp->lft[curLid] =
					sm_routing_get_lft_port_entry(switchp, curLid, xftPorts[curLid - portp->portData->lid]);
			}
		}
	}

	if (deltasRequired) {
		// rebalance the deltas
		_calculate_deltas_by_switch(topop);
	}

	if (topop->routingModule->funcs.setup_pgs) {
		// By the time this function has been called, the port group
		// mappings should have been invalidated for all switches that
		// had ports/links change directly on them.
		//
		// All switch pairs will have to have their PG mappings recomputed.
		// This does not imply that all switch PG mappings will change.
		for_all_switch_nodes(topop, switchp) {
			Node_t * otherSwitch = NULL;
			for_all_switch_nodes(topop, otherSwitch) {
				topop->routingModule->funcs.setup_pgs(topop, switchp, otherSwitch);
			}
		}
	}

	bitset_info_log(&topop->deltaLidBlocks, "deltaLidBlocks");
	return VSTATUS_OK;
}

static Status_t
_routing_func_copy_balanced_lfts_deltas(Topology_t *src_topop, Topology_t *dst_topop)
{
	Status_t status;
	Node_t  *switchp;
	if (new_endnodesInUse.nset_m || (src_topop->num_endports != dst_topop->num_endports)) {
		if (!bitset_init(&sm_pool, &dst_topop->deltaLidBlocks, dst_topop->maxLid/LFTABLE_LIST_COUNT+1)) {
			IB_LOG_ERROR_FMT(__func__, "Failed to init deltaLidBlocks");
			return VSTATUS_BAD;
		}
		dst_topop->deltaLidBlocks_init = 1;
		status = _calculate_balanced_lft_deltas(dst_topop);
		if(dst_topop->routingModule->funcs.can_send_partial_routes()) {
			for_all_switch_nodes(dst_topop, switchp) {
				sm_send_partial_lft(dst_topop, switchp, &dst_topop->deltaLidBlocks);
			}
		}
		bitset_free(&sm_topop->deltaLidBlocks);
		dst_topop->deltaLidBlocks_init=0;
	}
	else {
		status = _copy_balanced_lfts(dst_topop);
	}

	return status;
}

static Status_t
_init_switch_lfts(Topology_t * topop, int * routing_needed, int * rebalance)
{
	Status_t s=VSTATUS_OK;

	// Only work on sm_topop/sm_newTopology for now
	if (topop != sm_topop)
		return VSTATUS_BAD;

	if (topology_cost_path_changes || *rebalance || rebalanceGoodSweep) {
		// A topology change was indicated.  Re-calculate lfts with big hammer (rebalance).
		s = _calculate_balanced_lfts(topop);

		*rebalance = 1;
		*routing_needed = 1;
		routing_recalculated = 1;
		rebalanceGoodSweep = 0;

	}

	return s;
}

static Status_t
_calculate_balanced_lft(Topology_t *topop, Node_t *switchp)
{
	Node_t *nodep, *toSwitchp;
	Port_t *portp, *swPortp, *toSwitchPortp;
	Status_t status;
	uint8_t portGroup[128];
	int upDestCount = 0;
	int downDestCount = 0;
	int currentLid, numPorts, i, ioffset;
	int r, routingIterations;
	int ht, hfiTierEnd=0;
	int isUp = 1;

	if (sm_config.sm_debug_routing || sm_config.ftreeRouting.debug)
		IB_LOG_INFINI_INFO_FMT(__func__, "switch %s", switchp->nodeDesc.NodeString);

	if (!Is_Switch_Queued(topop, switchp)) {
		if (sm_config.ftreeRouting.debug)
			IB_LOG_INFINI_INFO_FMT(__func__, "Switch not queued %s", sm_nodeDescString(switchp));

		// Switch may not be added to tier switch group when no FIs in down path.
		// If so, doesn't matter if it is balanced.
		return sm_calculate_lft(topop, switchp);
	}

	// If we can't guarantee that all HFIs/FIs are on the same tier,
	// balancing the LFTs is more complicated.
	if (!sm_config.ftreeRouting.fis_on_same_tier) {
		hfiTierEnd = sm_config.ftreeRouting.tierCount-1;
	}

	status = sm_Node_init_lft(switchp, NULL);
	if (status != VSTATUS_OK) {
		IB_LOG_ERROR_FMT(__func__, "Failed to allocate space for LFT.");
		return status;
	}

	// if route last is indicated, balance over those HFIs on a second pass
	routingIterations = (strlen(sm_config.ftreeRouting.routeLast.member) == 0) ? 1 : 2;

	for (r=0; r<routingIterations; ++r) {
		// hfiTierEnd will be set to zero when config indicates all
		// HFIs are on same the same tier.  If not, we need to visit
		// all tiers since HFIs may be attached anywhere.
		for (ht=0; ht<=hfiTierEnd; ht++) {
			// Iterate over all switches on the FI/HFI tier.
			for_all_tier_switches(topop, toSwitchp, ht) {
				// If this switch has no FI/HFIs, skip it.
				if (!toSwitchp->edgeSwitch) continue;

				if ((r==1) && !toSwitchp->skipBalance) {
					// Second pass, done with this switch's attached HFIs.
					continue;
				}

				if (switchp == toSwitchp) {
					// handle direct attach - build LFT entries for
					// FI/HFIs attached to this switch.
					numPorts = 0;
				} else {
					// get a list of valid egress parts from switchp to toSwitchp.
					numPorts = topop->routingModule->funcs.get_port_group(topop, switchp, toSwitchp, portGroup);
					if (!numPorts) continue;

					// portGroup will all be up or down per spine first routing.
					swPortp = sm_get_port(switchp, portGroup[0]);

					isUp = (swPortp && swPortp->portData->uplink);
				}

				int pi = 0;
				for_all_physical_ports(toSwitchp, toSwitchPortp) {
					if (!sm_valid_port(toSwitchPortp) || toSwitchPortp->state <= IB_PORT_DOWN) continue;

					// If the node connected to this port isn't a FI or is
					// part of the skip balance list, skip to the next port.
					// It will be setup on second pass.
					nodep = sm_find_node(topop, toSwitchPortp->nodeno);
					if (!nodep) continue;
					if (nodep->nodeInfo.NodeType != NI_TYPE_CA) continue;
					if ((r==0) && nodep->skipBalance) {
						toSwitchp->skipBalance = 1;
						continue;
					}
					if ((r==1) && !nodep->skipBalance) {
						// Already programmed
						continue;
					}

					for_all_end_ports(nodep, portp) {
						if (!sm_valid_port(portp) || portp->state <= IB_PORT_DOWN) continue;

						i = 0;
						ioffset = 0;
						for_all_port_lids(portp, currentLid) {
							// Handle the case where switchp == toSwitchp.
							// In this case, the target LID(s) are directly
							// connected to the local switchp port.
							if (!numPorts) {
								switchp->lft[currentLid] =
									sm_routing_get_lft_port_entry(switchp, currentLid, portp->portno);
								continue;
							}

							if (sm_config.ftreeRouting.converge &&
								sm_config.ftreeRouting.tierCount == 3 && switchp->tier == 2 && isUp && r == 0) {
								// Converge at top of tree - gives better dispersion down routing
								// for 3 tier fat tree for pairwise traffic.
								// Passthru/converge work well with compute traffic, fall back to
								// original fat tree algorithm for route last device group.
								switchp->lft[currentLid] =
									sm_routing_get_lft_port_entry(switchp, currentLid, portGroup[toSwitchp->tierIndex % numPorts]);

							} else if (sm_config.ftreeRouting.passthru && r == 0) {
								// use passthru
								int tierAdjust = switchp->tier ? switchp->tier-1 : 0;
								switchp->lft[currentLid] =
									sm_routing_get_lft_port_entry(switchp, currentLid,
										portGroup[(i+pi+(tierAdjust*toSwitchp->tierIndex)) % numPorts]);

							} else if (isUp) {
								switchp->lft[currentLid] =
								sm_routing_get_lft_port_entry(switchp, currentLid,
									portGroup[(i+upDestCount + switchp->tierIndex*switchp->uplinkTrunkCnt) % numPorts]);

							} else {
								switchp->lft[currentLid] =
									sm_routing_get_lft_port_entry(switchp, currentLid,
										portGroup[(i+downDestCount + switchp->tierIndex) % numPorts]);
							}

							if (sm_config.ftreeRouting.debug)
								IB_LOG_INFINI_INFO_FMT(__func__, "Switch %s to %s lid 0x%x outport %d (of %d) tierIndex %d uplinkTrunk %d",
									sm_nodeDescString(switchp), sm_nodeDescString(nodep), currentLid,
									switchp->lft[currentLid], numPorts, switchp->tierIndex, switchp->uplinkTrunkCnt);

							incr_lids_routed(topop, switchp, switchp->lft[currentLid]);

							// Disperse lmc lids to different upstream switches
							if (isUp && (switchp->uplinkTrunkCnt > 1)) {
								i += switchp->uplinkTrunkCnt;
								if (((i-ioffset) % numPorts) == 0) {
									// When we have assigned an lmc lid to each trunk
									// and loop back to the first one, increment the
									// port index of the trunk so we don't use
									// the same port.
									i++;
									ioffset++;
								}
							} else {
								i++;
							}
						}
						if (!numPorts)
							continue;

						pi++;
						if (isUp) {
							upDestCount += 1;
						} else {
							downDestCount += 1;
						}
					}
				}
			}
		}
	}

	// Setup switch to switch routing
	for_all_switch_nodes(topop, nodep) {
		for_all_end_ports(nodep, portp) {
			if (!sm_valid_port(portp) || portp->state <= IB_PORT_DOWN) continue;
			topop->routingModule->funcs.setup_xft(topop, switchp, nodep, portp, portGroup);
			for_all_port_lids(portp, currentLid) {
				switchp->lft[currentLid] =
					sm_routing_get_lft_port_entry(switchp, currentLid,
						portGroup[currentLid - portp->portData->lid]);
			}
		}
		if (topop->routingModule->funcs.setup_pgs) {
			status = topop->routingModule->funcs.setup_pgs(topop, switchp, nodep);
		}
	}

	switchp->routingRecalculated = 1;

	return VSTATUS_OK;
}

static Status_t
_process_xml_config(void)
{
	if (sm_config.ftreeRouting.tierCount == 0 || sm_config.ftreeRouting.tierCount > FT_MAX_TIER) {
		IB_LOG_ERROR_FMT(__func__,
                	"Sm routing algorithm fattree requires TierCount setting between 1 and %d", FT_MAX_TIER);
		return VSTATUS_BAD;		
	}

	if (!sm_config.ftreeRouting.fis_on_same_tier && (strlen(sm_config.ftreeRouting.coreSwitches.member) == 0) ) {
		IB_LOG_ERROR_FMT(__func__,
			"Sm routing algorithm fattree requires CoreSwitches device group or HFIs on same tier");
		return VSTATUS_BAD;
	}

	if (sm_config.ftreeRouting.fis_on_same_tier && (strlen(sm_config.ftreeRouting.coreSwitches.member) != 0) ) {
		IB_LOG_WARN_FMT(__func__, "Sm routing algorithm fattree has FIsOnSameTier indicated, CoreSwitches has no effect");
	}

    if ((sm_config.adaptiveRouting.enable && sm_config.adaptiveRouting.fineGrained) && (sm_config.lmc != 0 || sm_config.lmc_e0 != 0)) {
        IB_LOG_WARN_FMT(__func__, 
                    "Can not set LMC or LMC_E0 when using FGAR, setting both to 0, SDR will be used instead");
        sm_config.lmc = 0;
		sm_config.lmc_e0 = 0;
    }
	if (sm_config.telem_exchange.enable && !sm_config.cong_exchange.enable) {
		IB_LOG_ERROR_FMT(__func__, "Telemetry exchange requires congestion exchange to be enabled.");
		return VSTATUS_BAD;
	}

	return VSTATUS_OK;
}

static Status_t
_init_scvl_maps(Qos_t *qos) {
	int i;

	// Fat tree should only have situation of 0, so situations 1-3 are being marked as invalid/undefined
	for (i = 0; i < STL_MAX_SCS; i++) {
		SIT_SC2VLT sitScVlInvalid = {
			.s.SC = i,
			.s.VL = 15,
			.s.Reserved = 0
		};
		qos->sitscvlt.SitSC2VLtMap[i].s.Sit1ScVl = sitScVlInvalid.AsReg16;
		qos->sitscvlt.SitSC2VLtMap[i].s.Sit2ScVl = sitScVlInvalid.AsReg16;
		qos->sitscvlt.SitSC2VLtMap[i].s.Sit3ScVl = sitScVlInvalid.AsReg16;
	}
	return VSTATUS_OK;
}


static Status_t
_make_fattree(RoutingModule_t * rm)
{
	rm->name = "fattree";
	rm->funcs.copy_routing = _routing_func_copy_balanced_lfts_deltas;
	rm->funcs.can_send_partial_routes = sm_routing_func_true;
	rm->funcs.fill_stl_downstream_portmap = _fill_stl_downstream_portmap;
	rm->funcs.fill_stl_switch_telemetry_exchange = _fill_stl_switch_telemetry_exchange;
    rm->funcs.fill_stl_switch_congestion_exchange = _fill_stl_switch_congestion_exchange;
	rm->funcs.init_switch_routing = _init_switch_lfts;
	rm->funcs.calculate_routes = _calculate_balanced_lft;
	rm->funcs.get_port_group = _get_port_group;
	rm->funcs.post_process_discovery = sm_routing_func_fattree_post_process_discovery;
	rm->funcs.do_spine_check = _do_spine_check;
	rm->funcs.process_xml_config = _process_xml_config;
	rm->funcs.init_switches_personalities = sm_routing_func_fattree_init_switches_personalities;
	rm->funcs.init_scvl_maps = _init_scvl_maps;

	return VSTATUS_OK;
}

Status_t
sm_fattree_init(void)
{
	Status_t s;
	s = sm_routing_addModuleFac("fattree", _make_fattree);

	return s;
}
