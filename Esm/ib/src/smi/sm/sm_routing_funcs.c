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
#include "sm_qos.h"
#include "sa_l.h"
#include "sm_dbsync.h"
#include "fm_xml.h"

// Internal Helper Functions

typedef struct GuidCounter
{
	uint64_t guid;
	uint32_t offset;
	uint32_t count;
} GuidCounter_t;

static int
_compare_guids(const void * arg1, const void * arg2)
{
	SwitchportToNextGuid_t * sport1 = (SwitchportToNextGuid_t *)arg1;
	SwitchportToNextGuid_t * sport2 = (SwitchportToNextGuid_t *)arg2;

	if (sport1->guid < sport2->guid)
		return -1;
	else if (sport1->guid > sport2->guid)
		return 1;
	else
		return 0;
}

static int
_compare_lids_routed(const void * arg1, const void * arg2)
{
	SwitchportToNextGuid_t * sport1 = (SwitchportToNextGuid_t *)arg1;
	SwitchportToNextGuid_t * sport2 = (SwitchportToNextGuid_t *)arg2;

	if (sport1->portp->portData->lidsRouted < sport2->portp->portData->lidsRouted)
		return -1;
	else if (sport1->portp->portData->lidsRouted > sport2->portp->portData->lidsRouted)
		return 1;
	else if (sport1->nextSwp->numLidsRouted < sport2->nextSwp->numLidsRouted) 
		return -1;
	else if (sport1->nextSwp->numLidsRouted > sport2->nextSwp->numLidsRouted)
		return 1;
	else
		return 0;
}

static int
_compare_guids_then_lids_routed(const void * arg1, const void * arg2)
{
	SwitchportToNextGuid_t * sport1 = (SwitchportToNextGuid_t *)arg1;
	SwitchportToNextGuid_t * sport2 = (SwitchportToNextGuid_t *)arg2;

	if (sport1->guid < sport2->guid)
		return -1;
	else if (sport1->guid > sport2->guid)
		return 1;
	else if (sport1->portp->portData->lidsRouted < sport2->portp->portData->lidsRouted)
		return -1;
	else if (sport1->portp->portData->lidsRouted > sport2->portp->portData->lidsRouted)
		return 1;
	else if (sport1->nextSwp->numLidsRouted < sport2->nextSwp->numLidsRouted) 
		return -1;
	else if (sport1->nextSwp->numLidsRouted > sport2->nextSwp->numLidsRouted)
		return 1;
	else
		return 0;
}

static int
_compare_lids_routed_then_guids(const void * arg1, const void * arg2)
{
	SwitchportToNextGuid_t * sport1 = (SwitchportToNextGuid_t *)arg1;
	SwitchportToNextGuid_t * sport2 = (SwitchportToNextGuid_t *)arg2;

	if (sport1->portp->portData->lidsRouted < sport2->portp->portData->lidsRouted)
		return -1;
	else if (sport1->portp->portData->lidsRouted > sport2->portp->portData->lidsRouted)
		return 1;
	else if (sport1->nextSwp->numLidsRouted < sport2->nextSwp->numLidsRouted) 
		return -1;
	else if (sport1->nextSwp->numLidsRouted > sport2->nextSwp->numLidsRouted)
		return 1;
	else if (sport1->guid < sport2->guid)
		return -1;
	else if (sport1->guid > sport2->guid)
		return 1;
	else if (sport1->portp->index < sport2->portp->index)
		return -1;
	else if (sport1->portp->index > sport2->portp->index)
		return 1;
	else
		return 0;
}

// -------------------------------------------------------------------------- //
//
//	This re-sorts an array of SwitchportToNextGuid_t structures by cycling
//  either the NodeGUID or SystemImageGUID.  The input is assumed to already
//  be numerically sorted by the desired GUID, and temporary data is stored
//  in a scratch space specified in the argument list, which must have room
//  for up to MaxNumberOfSwitchPorts * sizeof(GuidCounter_t)
//
//  As a superficial example, [1,1,2,2,2,3,3,3] would become [1,2,3,1,2,3,2,3]
//
static void
_guid_cycle_sort(SwitchportToNextGuid_t *ports, int portCount, void *scratch, int useSysGuid)
{
	int i, j;
	int uniqueGuids = 0;
	GuidCounter_t *gc = (GuidCounter_t*)scratch;
	SwitchportToNextGuid_t tmpPort;
	uint64_t prevGuid = 0;
	uint16_t sortIndex = 0;
	
	// any numerically ordered 1 or 2 element array is already done
	if (portCount <= 2)
		return;
	
	// collect info about how many of each guid there are, and
	// where in the array they are located
	//
	for (i = 0; i < portCount; i++) {
		if ((useSysGuid ? ports[i].sysGuid : ports[i].guid) != prevGuid) {
			gc[uniqueGuids].guid = useSysGuid ? ports[i].sysGuid : ports[i].guid;
			gc[uniqueGuids].offset = i;
			gc[uniqueGuids].count = 1;
			uniqueGuids++;
		} else {
			gc[uniqueGuids-1].count++;
		}
		ports[i].sortIndex = 0;
		prevGuid = useSysGuid ? ports[i].sysGuid : ports[i].guid;
	}
	
	// easy out scenarios: can't cycle [1,1,1,1] or [1,2,3,4]
	if (uniqueGuids <= 1 || uniqueGuids == portCount)
		return;
	
	// sort the array.  to preserve existing sort order of remaining
	// elements while determining cyclic order, we sort in 2 linear passes.
	// the first pass marks each element's final sort position
	//
	for (i = 0, j = 0; i < portCount; i++, j = (j + 1) % uniqueGuids) {
		// cycle to an available guid if necessary
		while (gc[j].count == 0) {
			j = (j + 1) % uniqueGuids;
		}
		ports[gc[j].offset++].sortIndex = sortIndex++;
		gc[j].count--;
	}
	
	// since the value we're sorting on is a final array index, we
	// can sort in one pass with < N swaps
	for (i = 0; i < portCount; i++) {
		// until we have the correct element in this position,
		// swap the current element into its final position
		while (ports[i].sortIndex != i) {
			memcpy(&tmpPort, &ports[i], sizeof(SwitchportToNextGuid_t));
			memcpy(&ports[i], &ports[tmpPort.sortIndex], sizeof(SwitchportToNextGuid_t));
			memcpy(&ports[tmpPort.sortIndex], &tmpPort, sizeof(SwitchportToNextGuid_t));
		}
	}
}

typedef struct {
	int matching; // true if we've found spines and are only
	              // considering them for routing
} SpineFirstState_t;

typedef enum {
	SPINE_FIRST_NONE,   // disabled or not matching
	SPINE_FIRST_FIRST,  // first match found
	SPINE_FIRST_MATCH,  // currently matching; match found
	SPINE_FIRST_NOMATCH // currently matching; no match found
} SpineFirstResult_t;

static __inline__ SpineFirstResult_t
_spine_first_test(SpineFirstState_t *state, Node_t *switchp, Port_t *portp, Node_t *next_nodep)
{
	if (switchp->nodeInfo.SystemImageGUID != next_nodep->nodeInfo.SystemImageGUID &&
		!portp->portData->uplink) {
		if (state->matching)
			// previously found spine but this isn't one; no match
			return SPINE_FIRST_NOMATCH;
		else
			// have not previously found a spine and this isn't one
			// either; keep returning none
			return SPINE_FIRST_NONE;
	}
	// sysimageguid matches or marked as uplink; this is a "spine"
	if (state->matching) return SPINE_FIRST_MATCH;
	// haven't matched yet; this is the first spine
	state->matching = 1;
	return SPINE_FIRST_FIRST;
}

static void
_balance_ports(Node_t *switchp, SwitchportToNextGuid_t *ordered_ports, int olen)
{
	int i, j;
#ifdef __VXWORKS__
	GuidCounter_t *scratch = (GuidCounter_t *)(ordered_ports + olen);
#else
	GuidCounter_t scratch[MAX_STL_PORTS] = {{0}};
#endif /* __VXWORKS__ */
	if (olen <= 0) return;

	if (switchp->internalLinks) {
		// no reason to sort on guid since only single link to each remote switch
		qsort(ordered_ports, olen, sizeof(SwitchportToNextGuid_t),
	      	_compare_lids_routed);
	} else {
		qsort(ordered_ports, olen, sizeof(SwitchportToNextGuid_t),
	      	_compare_guids_then_lids_routed);

		_guid_cycle_sort(ordered_ports, olen, (void*)(scratch), FALSE);
		for (i = 0, j = 0; i < olen; i++) {
			if (i == olen - 1 || ordered_ports[i].guid > ordered_ports[i+1].guid) {
				qsort(&ordered_ports[j], i - j + 1, sizeof(SwitchportToNextGuid_t),
			      	_compare_lids_routed_then_guids);
				j = i + 1;
			}
		}
	}
}

static Status_t
_handle_preassigned_sl(RoutingModule_t *rm, VirtualFabrics_t *vfs, bitset_t *usedSLs, int *numSCs)
{
	int qos;
	Status_t ret = VSTATUS_OK;

	for (qos=0; qos < vfs->number_of_qos_all; qos++) {
		QosConfig_t *pQos = &vfs->qos_all[qos];

		if (!pQos->qos_enable) {
			// Ignore any SLs set on nonQos VFs
			// Don't warn here. Config parser should have warned.
			if (pQos->base_sl != UNDEFINED_XML8) {
				pQos->base_sl = UNDEFINED_XML8;
			}
			if (pQos->resp_sl != UNDEFINED_XML8) {
				pQos->resp_sl = UNDEFINED_XML8;
			}
			if (pQos->mcast_sl != UNDEFINED_XML8) {
				pQos->mcast_sl = UNDEFINED_XML8;
			}
			continue;
		}

		if (pQos->base_sl != UNDEFINED_XML8) {
			if(!bitset_test(usedSLs, pQos->base_sl))
				*numSCs += rm->funcs.num_routing_scs(pQos->base_sl, 0);
			bitset_set(usedSLs, pQos->base_sl);
			if (rm->funcs.mcast_isolation_required() && pQos->contains_mcast) {
				if (pQos->mcast_sl == UNDEFINED_XML8) {
					IB_LOG_ERROR_FMT(__func__,
						"QOSGroup %s: Routing algorithm %s requires multicast isolation, but MulticastSL not configured",
						pQos->name, rm->name);
					ret = VSTATUS_BAD;
				} else if (pQos->mcast_sl == pQos->base_sl) {
					IB_LOG_ERROR_FMT(__func__,
						"QOSGroup %s: Routing algorithm %s requires multicast isolation, but MulticastSL matches BaseSL",
						pQos->name, rm->name);
					ret = VSTATUS_BAD;
				}
			}
		}
		if (pQos->resp_sl != UNDEFINED_XML8) {
			if(!bitset_test(usedSLs, pQos->resp_sl))
				*numSCs += rm->funcs.num_routing_scs(pQos->resp_sl, 0);
			bitset_set(usedSLs, pQos->resp_sl);
		}
		if (pQos->mcast_sl != UNDEFINED_XML8) {
			if(!bitset_test(usedSLs, pQos->mcast_sl))
				*numSCs += rm->funcs.num_routing_scs(pQos->mcast_sl, 1);
			bitset_set(usedSLs, pQos->mcast_sl);
			if (!rm->funcs.mcast_isolation_required() && pQos->base_sl != pQos->mcast_sl) {
					IB_LOG_WARN_FMT(__func__,
						"QOSGroup %s: Including configured MulticastSL %d, although routing algorithm %s doesn't require multicast isolation",
						pQos->name, (unsigned)pQos->mcast_sl, rm->name);
			}
		}
	}

	return ret;
}

static Status_t
_handle_unassigned_sl(QosConfig_t *pQos, uint8_t *sl, bitset_t *usedSLs, int *noqos, boolean highsls,
	int maxsl, char *text, int *numSCs, int scspersl)
{
	int newsl;
	if (*sl == UNDEFINED_XML8) {
		if (pQos->qos_enable || *noqos == -1){
			if (!highsls) {
				newsl = bitset_find_first_zero(usedSLs);
				if (newsl >= maxsl) {
					IB_LOG_ERROR_FMT(__func__, "QOSGroup %s: no unused SLs < %d available for %s",
						pQos->name, maxsl, text);
					return VSTATUS_BAD;
				}
			} else {
				newsl = bitset_find_last_zero(usedSLs);
				if (newsl == -1) {
					IB_LOG_ERROR_FMT(__func__, "QOSGroup: %s no unused SLs available for %s",
						pQos->name, text);
					return VSTATUS_BAD;
				}
			}
			bitset_set(usedSLs, newsl);
			*numSCs += scspersl;
			*sl = newsl;
			if (!pQos->qos_enable) *noqos = newsl;
		} else {
			*sl = *noqos;
		}
	}
	return VSTATUS_OK;
}

// The following functions are defined in sm_qos.c. They are
// particular to default implementation and so not exposed
// in sm_l.h
extern Status_t sm_update_bw(RoutingModule_t *rm, VirtualFabrics_t *VirtualFabrics);
extern Status_t sm_assign_scs_to_sls_FixedMap(RoutingModule_t *rm, VirtualFabrics_t *VirtualFabrics);
extern Status_t sm_assign_scs_to_sls_NonFixedMap(RoutingModule_t *rm, VirtualFabrics_t *VirtualFabrics);

// Routing Functions available to any routing algorithm

Status_t
sm_routing_func_pre_process_discovery_noop(Topology_t *topop, void **outContext)
{
	return VSTATUS_OK;
}

Status_t
sm_routing_func_discover_node_noop(Topology_t *topop, Node_t *nodep, void *context)
{
	return VSTATUS_OK;
}

Status_t
sm_routing_func_discover_node_port_noop(Topology_t *topop, Node_t *nodep, Port_t *portp, void *context)
{
	return VSTATUS_OK;
}

Status_t
sm_routing_func_post_process_discovery_noop(Topology_t *topop, Status_t discoveryStatus, void *context)
{
	return VSTATUS_OK;
}

Status_t
sm_routing_func_post_process_routing_noop(Topology_t *topop, Topology_t *old_topop, int *rebalance)
{
	return VSTATUS_OK;
}

Status_t
sm_routing_func_post_process_routing_copy_noop(Topology_t *src_topop, Topology_t *dst_topop, int *rebalance)
{
	return VSTATUS_OK;
}

Status_t
sm_routing_func_alloc_cost_matrix_floyds(Topology_t *topop)
{
	Status_t status;
	size_t   req_bytesCost, req_bytesPath;

	/* Allocate space for the cost and path matrix. */
	req_bytesCost = topop->max_sws * topop->max_sws * sizeof(uint16_t);
	if (req_bytesCost > topop->bytesCost) {
		topop->bytesCost = 0;

		if (topop->cost != NULL) {
			(void)vs_pool_free(&sm_pool, (void *)topop->cost);
			topop->cost = NULL;
		}

		status = vs_pool_alloc(&sm_pool, req_bytesCost, (void *)&topop->cost);
		if (status != VSTATUS_OK) {
			IB_LOG_ERRORRC("can't malloc cost array rc:", status);
			IB_EXIT(__func__, status);
			return status;
		}


		topop->bytesCost = req_bytesCost;
	}

	req_bytesPath = SM_PATH_SIZE(topop->max_sws);
	if (req_bytesPath > topop->bytesPath) {
		topop->bytesPath = 0;

		if (topop->path != NULL) {
			(void)vs_pool_free(&sm_pool, (void *)topop->path);
			topop->path = NULL;
		}

		status = vs_pool_alloc(&sm_pool, req_bytesPath, (void *)&topop->path);
		if (status != VSTATUS_OK) {
			IB_LOG_ERRORRC("can't malloc path array rc:", status);
			IB_EXIT(__func__, status);
			return status;
		}

		memset(topop->path, 0, req_bytesPath);
		topop->bytesPath = req_bytesPath;
	}

	return VSTATUS_OK;
}

Status_t
sm_routing_func_init_cost_matrix_floyds(Topology_t *topop)
{
	int i, j, k, ij, ik, ki, iNumNodes;
	Node_t *nodep, *neighborNodep;
	Port_t *portp;

	/* Set initial values. */
	for (i = 0, iNumNodes = 0; i < topop->max_sws; i++, iNumNodes += topop->max_sws) {
		for (j = 0, ij = iNumNodes; j <= i; j++, ij++) {
			topop->cost[ij] = topop->cost[Index(j,i)] = Cost_Infinity;
		}
	}

	/* Set the costs for known edges. */
	for_all_switch_nodes(topop, nodep) {
		i = nodep->swIdx;
		for_all_physical_ports(nodep, portp) {
			if (sm_valid_port(portp) && portp->state > IB_PORT_DOWN) {
				k = portp->nodeno;
				neighborNodep = sm_find_node(topop, k);
				if (neighborNodep == NULL) {
					IB_LOG_WARN("Node not found, can't adjust cost from node index", k);
					continue;
				} else if (neighborNodep->nodeInfo.NodeType != NI_TYPE_SWITCH) {
					/* we do not use end nodes in the algorithm, just switches */
					continue;
				} else {
					/* k is the switch's index in the switch list, not index in node list */
					k = neighborNodep->swIdx;
				}

				ik = Index(i, k);
				ki = Index(k, i);
				topop->cost[ik] = topop->cost[ki] = MIN(topop->cost[ik], sm_GetCost(portp->portData));

				sm_path_portmask_set(topop->path + ik, portp->index);
				sm_path_portmask_set(topop->path + ki, portp->portno);
			}
		}
	}

	/* Clear the costs for each node to itself. */
	for (i = 0, ij = 0; i < topop->max_sws; i++, ij += topop->max_sws + 1) {
		topop->cost[ij] = 0;
	}

	return VSTATUS_OK;
}

Status_t
sm_routing_func_calc_cost_matrix_floyds(Topology_t * topop, int switches, unsigned short * cost, SmPathPortmask_t * path)
{
	int i, j, k;
	int ij, ik, kj, oldik;
	int kNumNodes, iNumNodes, oldiNumNodes;
	unsigned short value;
	unsigned int total_cost = 0;
	unsigned int leastTotalCost = 0;
	unsigned int max_cost = 0;
	unsigned int leastWorstCaseCost = 0;
	uint64_t leastWorstCostSwitchGuid = 0;
	uint64_t leastTotalCostSwitchGuid = 0;
	unsigned int currRootTotalCost = 0;
	unsigned int currRootWorstCaseCost = 0;
	int curr_selection_sm_neighbor = 0;
	uint8_t	old_root_exists = 0;
	Node_t *nodep;
	Node_t *sw = topop->switch_head;

	if (switches != old_topology.max_sws || topology_passcount == 0) {
		topology_cost_path_changes = 1;
	}

	for (k = 0, kNumNodes = 0; k < switches; k++, kNumNodes += switches) {
#ifndef __VXWORKS__
#pragma omp parallel for private(j, ij, ik, kj, value) shared(cost, path)
#endif
		for (i = 0; i < switches; ++i) {

			ik = Index(i, k);

			if (cost[ik] == Cost_Infinity) {
				continue;
			}

			for (j = i + 1, ij = Index(i, j), kj = kNumNodes + i + 1; j < switches; ++j, ++ij, ++kj) {

				if ((value = cost[ik] + cost[kj]) < cost[ij]) {
					cost[ij] = value;
					// Take advantage of the fact that cost array is symmetric
					cost[Index(j, i)] = value;

					path[ij] = path[ik];
					path[Index(j, i)] = path[Index(j, k)];
					
				} else if (value == cost[ij]) {
					sm_path_portmask_merge(path + ij, path + ik);
					sm_path_portmask_merge(path + Index(j, i), path + Index(j, k));
				}
			}
		}

		if (smDebugPerf && (k & 0xFF) == 0xFF) {
			IB_LOG_INFINI_INFO_FMT(__func__, "completed run %d of %d", k, switches);
		}
	}

	/* All floyd costs are fully computed now and can be analyzed */
	while(sw) {
		total_cost = 0;
		max_cost = 0;
		k = sw->swIdx;
		for (i = 0, iNumNodes = 0, oldiNumNodes = 0; i < switches;
			 i++, iNumNodes += switches, oldiNumNodes += old_topology.max_sws) {

			ik = iNumNodes + k;

			if (i == k) {
				continue;
			}

			if (sm_useIdealMcSpanningTreeRoot && (cost[Index(k, i)] < Cost_Infinity)) {
				/* Calculate costs of switches to determine the best MC spanning tree root. */
				if (sm_mcSpanningTreeRoot_useLeastTotalCost) {
					total_cost += cost[Index(k, i)];
				} else if (sm_mcSpanningTreeRoot_useLeastWorstCaseCost) {
					if (cost[Index(k, i)] > max_cost)
						max_cost = cost[Index(k, i)];	
				}
			}
			

			/* PR 115770. If there is any switch cost/path change (including removal of switches),
			 * set topology_cost_path_changes which will force full LFT reprogramming for all switches.
			 */

			if (topology_cost_path_changes)
				continue;

			if ((k >= old_topology.max_sws) || (i >= old_topology.max_sws))
				continue;

			oldik = oldiNumNodes + k;

			if (old_topology.cost[oldik] != cost[ik]) {
				topology_cost_path_changes = 1;
			}
		}




		if (sm_useIdealMcSpanningTreeRoot) {
			if (sw && sw->nodeInfo.NodeGUID == sm_mcSpanningTreeRootGuid) {
				/* Note the current cost of the root switch. Its cost could have changed
				 * due to topology changes.
				 */
				if (sm_mcSpanningTreeRoot_useLeastTotalCost)
					currRootTotalCost = total_cost;

				if (sm_mcSpanningTreeRoot_useLeastWorstCaseCost)
					currRootWorstCaseCost = max_cost;
			}

			if (sm_mcSpanningTreeRoot_useLeastTotalCost) {
				if ((leastTotalCost == 0 || total_cost < leastTotalCost)) {
					leastTotalCost = total_cost;
					if (sw) {
						leastTotalCostSwitchGuid = sw->nodeInfo.NodeGUID;
						if (sw->swIdx == 0)
							curr_selection_sm_neighbor = 1;
						else
							curr_selection_sm_neighbor = 0;
					}
				} else if (curr_selection_sm_neighbor && (total_cost == leastTotalCost)) {
					/* prefer non SM neighbor when costs are same */
					if (sw && (sw->swIdx != 0)) {
						leastTotalCostSwitchGuid = sw->nodeInfo.NodeGUID;
						curr_selection_sm_neighbor = 0;
					}
				}
			}

			if (sm_mcSpanningTreeRoot_useLeastWorstCaseCost) {
				if (leastWorstCaseCost == 0 || max_cost < leastWorstCaseCost) {
					leastWorstCaseCost = max_cost;
					if (sw) {
						leastWorstCostSwitchGuid = sw->nodeInfo.NodeGUID;
						if (sw->swIdx == 0)
							curr_selection_sm_neighbor = 1;
						else
							curr_selection_sm_neighbor = 0;
					}
				} else if (curr_selection_sm_neighbor && (max_cost == leastWorstCaseCost)) {
					/* prefer non SM neighbor when costs are same */
					if (sw && (sw->swIdx != 0)) {
						leastWorstCostSwitchGuid = sw->nodeInfo.NodeGUID;
						curr_selection_sm_neighbor = 0;
					}

				}
			}

		}
		sw = sw->type_next;
	}




	if (!sm_useIdealMcSpanningTreeRoot)
		return VSTATUS_OK;

	/* Based on the calculations, select the MC Spanning Tree Root Switch */

	old_root_exists = 0;
	if (sm_mcSpanningTreeRootGuid) {
		/* If we identified a root in a previous sweep or if we have just take over
		 * from a master, does the old root still exist ?*/
		if (sm_find_guid(topop, sm_mcSpanningTreeRootGuid)) 
			old_root_exists = 1;
	}
	
	if (sm_mcSpanningTreeRoot_useLeastTotalCost) {
		if (!old_root_exists) {
			if (smDebugPerf && sm_mcSpanningTreeRootGuid) {
				IB_LOG_INFINI_INFO_FMT(__func__,
					 "MC Spanning tree root switch disappeared, changing to new one.");
			}
			if (vs_lock(&sm_mcSpanningTreeRootGuidLock) != VSTATUS_OK) {
				IB_LOG_ERROR0("error in getting mcSpanningTreeRootGuidLock");
				return VSTATUS_OK;
			}
			sm_mcSpanningTreeRootGuid = leastTotalCostSwitchGuid; 
	        (void)vs_unlock(&sm_mcSpanningTreeRootGuidLock);
			currRootTotalCost = leastTotalCost;
			if (smDebugPerf) {
				IB_LOG_INFINI_INFO_FMT(__func__,
					 "MC Spanning Tree Root switch selected. Guid "FMT_U64, sm_mcSpanningTreeRootGuid);
			}
		} else {
			/* change root only if the delta between current root cost and
			 * the newly identified switch's cost is greater than the threshold */
			 if (currRootTotalCost && (leastTotalCost < currRootTotalCost)) {
				unsigned int delta = currRootTotalCost - leastTotalCost;
				if (((delta*100)/currRootTotalCost) >= sm_mcRootCostDeltaThreshold) {
					if (smDebugPerf) {
						IB_LOG_INFINI_INFO_FMT(__func__,
						 "Changing MC Spanning Tree Root Switch. "
						 "Least total cost Old Root %d New Root %d. Delta is above threshold value of %d%%.",
						 currRootTotalCost, leastTotalCost, sm_mcRootCostDeltaThreshold);
					}
					if (vs_lock(&sm_mcSpanningTreeRootGuidLock) != VSTATUS_OK) {
						IB_LOG_ERROR0("error in getting mcSpanningTreeRootGuidLock");
						return VSTATUS_OK;
					}
					sm_mcSpanningTreeRootGuid = leastTotalCostSwitchGuid; 
			        (void)vs_unlock(&sm_mcSpanningTreeRootGuidLock);
					currRootTotalCost = leastTotalCost;
				} else if (smDebugPerf) {
					IB_LOG_INFINI_INFO_FMT(__func__,
					 "Not changing MC root switch. "
					 "Delta of Current root cost %d new least total cost %d below threshold value of %d%%",
					 currRootTotalCost, leastTotalCost, sm_mcRootCostDeltaThreshold);
				}
			} 
		}
	}

	if (sm_mcSpanningTreeRoot_useLeastWorstCaseCost) {
		if (!old_root_exists) {
			if (smDebugPerf && sm_mcSpanningTreeRootGuid) {
				IB_LOG_INFINI_INFO_FMT(__func__,
					 "MC Spanning tree root switch disappeared, changing to new one.");
			}
			if (vs_lock(&sm_mcSpanningTreeRootGuidLock) != VSTATUS_OK) {
				IB_LOG_ERROR0("error in getting mcSpanningTreeRootGuidLock");
				return VSTATUS_OK;
			}
			sm_mcSpanningTreeRootGuid = leastWorstCostSwitchGuid;
	        (void)vs_unlock(&sm_mcSpanningTreeRootGuidLock);
			currRootWorstCaseCost = leastWorstCaseCost;
			if (smDebugPerf) {
				IB_LOG_INFINI_INFO_FMT(__func__,
					 "MC Spanning Tree Root switch selected. Guid "FMT_U64, sm_mcSpanningTreeRootGuid);
			}
		} else {
			/* change root only if the delta between current root cost and
			 * the newly identified switch's cost is greater than the threshold */
			 if (currRootWorstCaseCost && (leastWorstCaseCost < currRootWorstCaseCost)) {
				unsigned int delta = currRootWorstCaseCost - leastWorstCaseCost;
				if (((delta*100)/currRootWorstCaseCost) >= sm_mcRootCostDeltaThreshold)	{
					if (smDebugPerf) {
						IB_LOG_INFINI_INFO_FMT(__func__,
						 "Changing MC Spanning Tree Root Switch."
						 "Least worst case cost Old Root %d New Root %d. Delta is above threshold value of %d%%.",
						 currRootWorstCaseCost, leastWorstCaseCost, sm_mcRootCostDeltaThreshold);
					}
					if (vs_lock(&sm_mcSpanningTreeRootGuidLock) != VSTATUS_OK) {
						IB_LOG_ERROR0("error in getting mcSpanningTreeRootGuidLock");
						return VSTATUS_OK;
					}
					sm_mcSpanningTreeRootGuid = leastWorstCostSwitchGuid;
			        (void)vs_unlock(&sm_mcSpanningTreeRootGuidLock);
					currRootWorstCaseCost = leastWorstCaseCost;
				} else if (smDebugPerf) {
					IB_LOG_INFINI_INFO_FMT(__func__,
					 "Not changing MC root switch. "
					 "Delta of Current root cost %d new least worst case cost %d below threshold value of %d%%",
					 currRootWorstCaseCost, leastWorstCaseCost, sm_mcRootCostDeltaThreshold);
				}

			} 
		}
	}

	/* communicate MC Root switch guid to standby SMs*/
	(void)sm_dbsync_syncMCRoot(DBSYNC_TYPE_FULL);

	if (smDebugPerf) {
		int found = 0;

		for_all_switch_nodes(topop, nodep) {
			if (sm_mcSpanningTreeRoot_useLeastTotalCost &&
					(nodep->nodeInfo.NodeGUID == leastTotalCostSwitchGuid)) {
				IB_LOG_INFINI_INFO_FMT(__func__,
						 "Least total cost is %d. Switch is %s Guid "FMT_U64,
						 leastTotalCost, sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID);
				found++;
			}
		
			if (sm_mcSpanningTreeRoot_useLeastWorstCaseCost &&
					(nodep->nodeInfo.NodeGUID == leastWorstCostSwitchGuid)) {
				IB_LOG_INFINI_INFO_FMT(__func__,
						 "Least worst case cost is %d. Switch is %s Guid "FMT_U64,
						 leastWorstCaseCost, sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID);
				found++;
			}

			if (nodep->nodeInfo.NodeGUID == sm_mcSpanningTreeRootGuid) {
				IB_LOG_INFINI_INFO_FMT(__func__,
					"Current Multicast Spanning Tree Root is %s Guid "FMT_U64,
					sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID);
				if (currRootTotalCost) {
					IB_LOG_INFINI_INFO_FMT(__func__,
						 "Current Spanning Tree Root Total cost is %d ", currRootTotalCost);
				}
				if (currRootWorstCaseCost) {
					IB_LOG_INFINI_INFO_FMT(__func__,
						 "Current Spanning Tree Root Least worst case cost is %d ", currRootWorstCaseCost);
				}

				found++;
			}

			if (found == 3)
				break;
		}
	}
	return VSTATUS_OK;
}

int
sm_routing_func_routing_mode_noop(void)
{
	return STL_ROUTE_NOP;
}

int
sm_routing_func_routing_mode_linear(void)
{
	return STL_ROUTE_LINEAR;
}

boolean
sm_routing_func_false(void)
{
	return 0;
}

boolean
sm_routing_func_true(void)
{
	return 1;
}

boolean
sm_routing_func_node_false(Topology_t *topop, Node_t *nodep)
{
	return 0;
}

int
sm_routing_func_routing_mode_hierarchical(void)
{
	return STL_ROUTE_HIERARCHICAL;
}

Status_t
sm_routing_func_get_hier_selects_none(Topology_t * topop, Node_t* switchp, HFT_SELECT_DATA* oportSelectMask, int* numEntries, STL_HFT_SELECT **sel)
{
	return VSTATUS_BAD;
}

STL_LID
sm_routing_func_get_reserved_lid(Topology_t * topop, Node_t * nodep, const Port_t* portp)
{
	return STL_LID_RESERVED;
}

Status_t
sm_routing_func_copy_routing_noop(Topology_t *src_topop, Topology_t *dst_topop)
{
	return VSTATUS_OK;
}

Status_t
sm_routing_func_copy_routing_lfts(Topology_t *src_topop, Topology_t *dst_topop)
{
	Status_t status;
	Node_t   *nodep, *oldNodep;
	int      lftLength;

	for_all_switch_nodes(dst_topop, nodep) {

		if (nodep->switchInfo.LinearFDBCap == 0) {
			IB_LOG_ERROR_FMT(__func__, "switch doesn't support lft: %s",
			       sm_nodeDescString(nodep));
			continue;
		}

		oldNodep = sm_find_guid(src_topop, nodep->nodeInfo.NodeGUID);
		if (  oldNodep == NULL || oldNodep->lft == NULL
		   || nodep->switchInfo.LinearFDBTop != oldNodep->switchInfo.LinearFDBTop) {
			if (sm_config.sm_debug_routing)
				IB_LOG_INFINI_INFO_FMT(__func__, "Full LFT for switch %s on old node checks", sm_nodeDescString(nodep));
			status = sm_setup_lft(dst_topop, nodep);
			continue;
		}

		if (  nodep->initPorts.nset_m
		   || !bitset_equal(&nodep->activePorts, &oldNodep->activePorts)) {
			// Active ports changed or moved, recalculate LFTs for this switch if change involved ISL.
			if (dst_topop->routingModule->funcs.handle_fabric_change(dst_topop, oldNodep, nodep)) {
				if (sm_config.sm_debug_routing)
					IB_LOG_INFINI_INFO_FMT(__func__, "Full LFT on port change for switch %s", sm_nodeDescString(nodep));
				status = sm_setup_lft(dst_topop, nodep);
				continue;
			}
		}

		// PR-119954: This PR identified a memory leak that resulted in code in sm_routing_route_old_switch() being executed when 
		//			  nodep->lft pointed to an lft that was already allocated.  This resulted in a new lft being allocated without
		//			  freeing the already allocated lft.  The following is similar code.  While the following
		//			  code is not expected to be executed when node->lft is not zero, the following code has been added to 
		//			  free the lft if node->lft is found to be non NULL.  This will insure that no memory leak can occur.
		if (nodep->lft) {
			if (sm_config.sm_debug_routing)
				IB_LOG_INFINI_INFO_FMT(__func__, "new lft - switch %s nodep %p nodep->index %u nodep->lft %p",
						sm_nodeDescString(nodep), nodep, nodep->index, nodep->lft);
			vs_pool_free(&sm_pool, nodep->lft);
			nodep->lft = NULL;
		}
		lftLength = sizeof(PORT) * ROUNDUP(nodep->switchInfo.LinearFDBTop+1,MAX_LFT_ELEMENTS_BLOCK);
		if ((status = vs_pool_alloc(&sm_pool, lftLength, (void *)&nodep->lft)) != VSTATUS_OK) {
			IB_FATAL_ERROR_NODUMP("default_copy_routing_lfts: CAN'T ALLOCATE SPACE FOR NODE'S LFT;  OUT OF MEMORY IN SM MEMORY POOL!  TOO MANY NODES!!");
			return status;
		}

		memcpy((void *)nodep->lft, (void *)oldNodep->lft, lftLength);

		// Recover lidsRouted
		if (nodep->oldExists) {
			Node_t *oldnodep = nodep->old;
			if (oldnodep) {
				Port_t *portp, *oldportp;
				if (!nodep->numLidsRouted) nodep->numLidsRouted = oldnodep->numLidsRouted;
				for_all_ports(nodep, portp) {
					if (sm_valid_port(portp)) {
						oldportp = sm_get_port(oldnodep, portp->index);
						if (sm_valid_port(oldportp)) {
							portp->portData->lidsRouted = oldportp->portData->lidsRouted;
							/* PR: 143104 Get numLidsRouted from the next Switch, if it existed in the old topology. 
							 * Note the NodeGUID comparison below is a sanity check */
							Node_t *nextSwp = sm_find_node(dst_topop, portp->nodeno);
							if (nextSwp && (nextSwp->nodeInfo.NodeType == NI_TYPE_SWITCH) && nextSwp->oldExists) {
								Node_t *oldnextSwp = nextSwp->old;
								if (!nextSwp->numLidsRouted && (nextSwp->nodeInfo.NodeGUID == oldnextSwp->nodeInfo.NodeGUID))
									nextSwp->numLidsRouted = oldnextSwp->numLidsRouted;
							}
						}
					}
				}
			}
		}

		if (nodep->arSupport) {
			if (nodep->pgt && oldNodep->pgt) {
				memcpy((void *)nodep->pgt, (void *)oldNodep->pgt, sizeof(STL_PORTMASK)*(nodep->switchInfo.PortGroupCap));
				nodep->pgtLen = oldNodep->pgtLen;
			}
			if (nodep->arSupport && oldNodep->pgft) {
				sm_Node_copy_pgft(nodep, oldNodep);
			}

			sm_Node_prune_portgroups(nodep);
		}

		if (  new_endnodesInUse.nset_m
		   || src_topop->num_endports != dst_topop->num_endports) {
			// End node change, calculate deltas LFT changes to switch.
			if (sm_config.sm_debug_routing)
				IB_LOG_INFINI_INFO_FMT(__func__, "Delta route calc for additional endports for switch %s",
						sm_nodeDescString(nodep));
			status = sm_setup_lft_deltas(src_topop, dst_topop, nodep);

		} else if (sm_config.sm_debug_routing) {
				IB_LOG_INFINI_INFO_FMT(__func__, "Copied LFTs for switch %s",
						sm_nodeDescString(nodep));
		}
	}

	status = sm_dispatch_wait(&sm_asyncDispatch);
	if (status != VSTATUS_OK) {
		sm_dispatch_clear(&sm_asyncDispatch);
		IB_LOG_ERROR_FMT(__func__,
			"Failed to wait for dispatcher completion (rc %d)", status);
		return status;
	}

	return VSTATUS_OK;
}

Status_t
sm_routing_func_init_switch_routing_lfts(Topology_t * topop, int * routing_needed, int * rebalance)
{
	Status_t s = VSTATUS_OK;

	// Only work on sm_topop/sm_newTopology for now
	if (topop != sm_topop)
		return VSTATUS_BAD;

	if (topology_cost_path_changes || *rebalance) {

		// A topology change was indicated.  Re-calculate lfts with big hammer (rebalance).
		// If not, copy and delta updates handled by main topology method.
		s = sm_calculate_all_lfts(topop);
		*rebalance = 1;
		routing_recalculated = 1;
	}

	return s;
}

Status_t
sm_routing_func_calculate_lft(Topology_t * topop, Node_t * switchp)
{
	return sm_calculate_lft(topop, switchp);
}


// -------------------------------------------------------------------------- //
//
//	This is a common routine used by the LFT and RFT routines to parse
//	out what the path is through the fabric in order to setup the routing
//	tables.
//  See sm_l.h for parameter documentation
Status_t
sm_routing_func_setup_xft(Topology_t *topop, Node_t *switchp, Node_t *nodep, Port_t *orig_portp, uint8_t *portnos)
{
	int i, j;
	uint8_t numLids;
	int lidsRoutedInc;
	int offset=0;
	int end_port = 0;
#ifdef __VXWORKS__
        SwitchportToNextGuid_t *ordered_ports = (SwitchportToNextGuid_t *)topop->pad;
        memset(ordered_ports, 0, (sizeof(SwitchportToNextGuid_t) + sizeof(GuidCounter_t)) * switchp->nodeInfo.NumPorts);
#else
        SwitchportToNextGuid_t ordered_ports[MAX_STL_PORTS] = {{0}};
#endif /* __VXWORKS__ */

	IB_ENTER(__func__, switchp, nodep, orig_portp, 0);
	
	numLids =  1 << sm_get_lid_path_bits(topop, orig_portp->portData->lmc);

	lidsRoutedInc = ((nodep->nodeInfo.NodeType != NI_TYPE_SWITCH) ? 1 : 0);
	memset((void*)portnos, 0xff, sizeof(uint8_t) * numLids);
	
	//
	//	If this is a FI, then we look for a path to the
	//	switch it is connected to.
	//
    i = switchp->swIdx;
    if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {
        j = nodep->swIdx;
    } else {
		Node_t *ntp = sm_find_node(topop, orig_portp->nodeno);
		if (ntp) {
			j = ntp->swIdx;
		} else {
			Node_t *ntp = orig_portp->portData->nodePtr;
			IB_LOG_ERROR_FMT(__func__,
				"Failed to find neighbor node %u, "FMT_U64" from NodeGUID "FMT_U64" Port %d"FMT_PN,
				orig_portp->nodeno, ntp->nodeInfo.NodeGUID, nodep->nodeInfo.NodeGUID, orig_portp->index,
				sm_GetLogPortName(orig_portp));
			j = -1;
			return VSTATUS_BAD;
		}
    }

	//
	//	If this node is hooked directly to the switch in question, we know the
	//	answer.
	//
	if (j == i) {
		// Nota Bene: note the implicit assumption that port numbers 
		// are 8 bits long..
		memset(portnos, orig_portp->portno, numLids);
		IB_EXIT(__func__, VSTATUS_OK);
		return VSTATUS_OK;
	}

	//
	//	We now are in a situation where in order to get from node[i]
	//	to node[j], we need to send to node[nodeno].  We need to find
	//	the ports which go to node[nodeno].
	//
	if (sm_get_lid_path_bits(sm_topop, orig_portp->portData->lmc) == 0) {
		// select best port, _select_ports will return 1 or 0 (no path)
		if ((end_port =  topop->routingModule->funcs.select_ports(topop, switchp, j, ordered_ports, 1)) == 0) {
			IB_LOG_ERROR_FMT(__func__,
				"Failed to find an outbound port on NodeGUID "FMT_U64" to NodeGUID "FMT_U64" Port %d"FMT_PN,
				switchp->nodeInfo.NodeGUID, nodep->nodeInfo.NodeGUID, orig_portp->index,
				sm_GetLogPortName(orig_portp));
			IB_EXIT(__func__, VSTATUS_BAD);
			return VSTATUS_BAD;
		}

		portnos[0] = ordered_ports[0].portp->index;

		// update number of LIDs routed through the chosen port
		if (portnos[0] != 0xff && nodep->nodeInfo.NodeType != NI_TYPE_SWITCH) {
			ordered_ports[0].portp->portData->lidsRouted += lidsRoutedInc;
			ordered_ports[0].nextSwp->numLidsRouted += lidsRoutedInc;
		}

	} else { // lmc > 0
		end_port =  topop->routingModule->funcs.select_ports(topop, switchp, j, ordered_ports, 0);
		if (!end_port) {
			IB_LOG_ERROR_FMT(__func__,
				"Failed to find outbound ports on NodeGUID "FMT_U64" to NodeGUID "FMT_U64" Port %d"FMT_PN,
				switchp->nodeInfo.NodeGUID, nodep->nodeInfo.NodeGUID, orig_portp->index,
				sm_GetLogPortName(orig_portp));
			IB_EXIT(__func__, VSTATUS_BAD);
			return VSTATUS_BAD;
		}
		if(end_port > MAX_STL_PORTS) {
			IB_LOG_ERROR_FMT(__func__,"Number of ports are greater than maximum number of ports");
			IB_EXIT(__func__, VSTATUS_BAD);
			return VSTATUS_BAD;
		}

		// balance the port order to filter the best to the top
		_balance_ports(switchp, ordered_ports, end_port);

		// reduce to the best 2^LMC paths
		if (end_port > numLids) end_port = numLids;

		// balance the final set of paths in terms of the base lid
		// by selecting an appropriate offset

		offset = sm_balance_base_lids(ordered_ports, end_port);

		// fill in outbound port number array
		for (i = 0; i < numLids; i++) {
			j = (i + offset) % end_port;
			portnos[i] = ordered_ports[j].portp->index;
			ordered_ports[j].portp->portData->lidsRouted += lidsRoutedInc;
			ordered_ports[j].nextSwp->numLidsRouted += lidsRoutedInc;
		}
		++ordered_ports[offset].portp->portData->baseLidsRouted;
		++ordered_ports[offset].nextSwp->numBaseLidsRouted;
	}

	if (portnos[0] == 0xff && smDebugPerf) {
		IB_LOG_INFINI_INFO_FMT(__func__, "Failed to setup LID 0x%.4X for switch[%d : "FMT_U64"] %s",
		       orig_portp->portData->lid, switchp->index, switchp->nodeInfo.NodeGUID, sm_nodeDescString(switchp));
	}

	IB_EXIT(__func__, VSTATUS_OK);
	return VSTATUS_OK;
}

// selects all best ports to the provided switch index
// returns the number of ports found (0 if none)
//
// ** Note: This is one of the hottest functions in the FM. **MODIFY WITH CAUTION**
int
sm_routing_func_select_ports(Topology_t *topop, Node_t *switchp, int endIndex, SwitchportToNextGuid_t *ordered_ports, boolean selectBest)
{
	int      i, j;
	uint16_t cur_speed = 0;
	uint16_t best_speed = 0;
	uint16_t best_lidsRouted = 0xffff;
	uint32_t best_switchLidsRouted = 0xffffffff;
	Node_t   *next_nodep;
	Port_t   *portp;
	SpineFirstState_t sfstate;
	SpineFirstResult_t sfres;
	SmPathPortmask_t ports;
	uint8_t cport;
	uint8_t doSpineCheck;
	uint8_t end_port = 0;

	i = switchp->swIdx;
	j = endIndex;
	ports = topop->path[Index(i, j)];

	sfstate.matching = 0;

	doSpineCheck =  topop->routingModule->funcs.do_spine_check(topop, switchp);

	while ((cport = sm_path_portmask_pop_first(&ports))) {

		portp = sm_get_port(switchp, cport);
		if (!sm_valid_port(portp) || portp->state <= IB_PORT_DOWN)
			continue;
		
		next_nodep = sm_find_node(topop, portp->nodeno);
		if (next_nodep == NULL)
			continue;

		if (i == next_nodep->swIdx)
			continue; // avoid loopback links

		if (doSpineCheck) {
			sfres = _spine_first_test(&sfstate, switchp, portp, next_nodep);
			switch (sfres) {
			case SPINE_FIRST_FIRST:
				// spine first is enabled and this is the first.
				// override anything we've previously seen with this
				best_speed = sm_GetSpeed(portp->portData);
				best_lidsRouted = portp->portData->lidsRouted;
				best_switchLidsRouted = next_nodep->numLidsRouted;
				ordered_ports[0].portp = portp;
				ordered_ports[0].guid = next_nodep->nodeInfo.NodeGUID;
				ordered_ports[0].sysGuid = next_nodep->nodeInfo.SystemImageGUID;
				ordered_ports[0].nextSwp = next_nodep;
				end_port = 1;
				continue;
			case SPINE_FIRST_NOMATCH:
				// we're only considering spines, and this isn't one.
				// discard it
				continue;
			case SPINE_FIRST_MATCH:
				// we've seen at least one spine so far... is this one better?
				// fall through to default behavior to determine
			case SPINE_FIRST_NONE:
				// spine first is not enabled or there are no spines off this
				// node so far.  balance normally
				break;
			}
		}

		cur_speed = portp->portData->portSpeed;
		if (cur_speed >= best_speed) {
			if (cur_speed > best_speed) {
				best_speed = cur_speed;
				best_lidsRouted = portp->portData->lidsRouted;
				best_switchLidsRouted = next_nodep->numLidsRouted;
				end_port = 0;
			}
			else if (selectBest) {
				if (portp->portData->lidsRouted < best_lidsRouted) {
					best_lidsRouted = portp->portData->lidsRouted;
					best_switchLidsRouted = next_nodep->numLidsRouted;
					end_port = 0;
				}
				else if (portp->portData->lidsRouted == best_lidsRouted &&
						next_nodep->numLidsRouted < best_switchLidsRouted) {
					best_switchLidsRouted = next_nodep->numLidsRouted;
					end_port = 0;
				}
				else {
					continue;
				}
			}

			ordered_ports[end_port].portp = portp;
			ordered_ports[end_port].guid = next_nodep->nodeInfo.NodeGUID;
			ordered_ports[end_port].sysGuid = next_nodep->nodeInfo.SystemImageGUID;
			ordered_ports[end_port].nextSwp = next_nodep;
			++end_port;
		}
	}

	return end_port;
}

Status_t
sm_routing_func_setup_pgs(struct _Topology *topop, struct _Node * srcSw, struct _Node * dstSw)
{
#ifdef __VXWORKS__
	SwitchportToNextGuid_t *ordered_ports = (SwitchportToNextGuid_t *)topop->pad;
	memset(ordered_ports, 0, sizeof(SwitchportToNextGuid_t) * srcSw->nodeInfo.NumPorts);
#else
	SwitchportToNextGuid_t ordered_ports[MAX_STL_PORTS] = {{0}};
#endif /* __VXWORKS__ */

	if (!srcSw || !dstSw) {
		IB_LOG_ERROR_FMT(__func__, "Invalid source or destination pointer.");
		return VSTATUS_BAD;
	}

	if (srcSw->nodeInfo.NodeType != NI_TYPE_SWITCH) {
		IB_LOG_ERROR_FMT(__func__, "%s (0x%"PRIx64") is not a switch.",
			srcSw->nodeDesc.NodeString,
			srcSw->nodeInfo.NodeGUID);
		return VSTATUS_BAD;
	}

	// Optimization. Don't waste time if AR is turned off, if
	// the destination isn't a switch or if source == dest.
	// FGAR will not use this and port groups may not be allocated
	if (dstSw->nodeInfo.NodeType != NI_TYPE_SWITCH ||
        srcSw->swIdx == dstSw->swIdx ||
		!sm_adaptiveRouting.enable || sm_adaptiveRouting.fineGrained || !srcSw->arSupport) {
		return VSTATUS_OK;
	}

	// If port0 isn't valid, we can't finish the calculations.
	if (!sm_valid_port(&dstSw->port[0])) {
		IB_LOG_ERROR_FMT(__func__, "%s (0x%"PRIx64") does not have valid port0 data.",
			srcSw->nodeDesc.NodeString,
			srcSw->nodeInfo.NodeGUID);
		return VSTATUS_BAD;
	}

	int end_port =  topop->routingModule->funcs.select_ports(topop, srcSw, dstSw->swIdx, ordered_ports, 0);
	if (end_port <= 1) {
		return VSTATUS_OK;
	}

	// pgt is dereferenced below; guard here after the early-exit so switches
	// that don't need port groups (end_port <= 1) are not failed unnecessarily.
	if (!srcSw->pgt) {
		IB_LOG_ERROR_FMT(__func__, "%s (0x%"PRIx64") does not have a valid PGT.",
			sm_nodeDescString(srcSw),
			srcSw->nodeInfo.NodeGUID);
		return VSTATUS_BAD;
	}

	STL_PORTMASK pgMask = 0;
	int i;
	for (i = 0; i < end_port; ++i) {
		if (ordered_ports[i].portp->index == 0 ||
			ordered_ports[i].portp->index > sizeof(pgMask)*8) {
			continue;
		}

		// Cast is necessary to prevent compiler from interpreting '1' as a signed
		// int32, converting it to an int64, then or'ing
		pgMask |= (((uint64)1) << (ordered_ports[i].portp->index - 1));
	}

	uint8_t pgid;

	// This just adds PGs to the PGT until all entries
	// are exhausted; it doesn't do anything to ensure that the PGs added are optimal or better than others
	int rc = sm_Push_Port_Group(srcSw->pgt, pgMask, &pgid, &srcSw->pgtLen, srcSw->switchInfo.PortGroupCap);

	if (rc >= 0) {
		srcSw->arChange |= (rc > 0);
		srcSw->switchInfo.PortGroupTop = srcSw->pgtLen;

		//PGFT is independent of LFT with LMC, though it's supposed to reuse the LMC data
		PORT * pgft = sm_Node_get_pgft_wr(srcSw);
		uint32_t pgftLen = sm_Node_get_pgft_size(srcSw);

		if (!pgft) {
			IB_LOG_ERROR_FMT(__func__, "Failed to acquire memory for PGFT");
			return VSTATUS_BAD;
		}

		// Add every lid of dstSw to srSw's pgft.
		// (assuming the lid is < the pgftLen)
		STL_LID portLid = 0;
		for_all_port_lids(&dstSw->port[0], portLid) {
			if (portLid < pgftLen) {
				srcSw->arChange |= (pgft[portLid] != pgid);
				pgft[portLid] = pgid;
			}
		}

		// iterate through the end nodes attached to dstSw,
		// adding their LIDs to the pgft.
		// (assuming the lid is < the pgftLen)
		Port_t * edgePort = NULL;
		for_all_physical_ports(dstSw, edgePort) {
			if (!sm_valid_port(edgePort) || edgePort->state <= IB_PORT_DOWN)
				continue;
			Node_t * endNode = NULL;
			Port_t * endPort = sm_find_neighbor_node_and_port(topop, edgePort, &endNode);

			if (!endNode || endNode->nodeInfo.NodeType != NI_TYPE_CA)
				continue;
			if (!endPort || !sm_valid_port(endPort))
				continue;

			for_all_port_lids(endPort, portLid) {
				if (portLid < pgftLen) {
				srcSw->arChange |= (pgft[portLid] != pgid);
				pgft[portLid] = pgid;
			}
		}
	}
	}

	return VSTATUS_OK;
}

int
sm_routing_func_get_port_group(Topology_t *topop, Node_t *switchp, Node_t *nodep, uint8_t *portnos)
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

	qsort(ordered_ports, end_port, sizeof(SwitchportToNextGuid_t), _compare_guids);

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

Status_t
sm_routing_func_select_slsc_map(Topology_t *topop, Node_t *nodep,
    Port_t *in_portp, Port_t *out_portp, STL_SLSCMAP *outSlscMap)
{
	return sm_select_slsc_map(topop, nodep, in_portp, out_portp, outSlscMap);
}

Status_t
sm_routing_func_select_scsl_map(Topology_t *topop, Node_t *nodep,
    Port_t *in_portp, Port_t *out_portp, STL_SCSLMAP *outScslMap)
{
	return sm_select_scsl_map(topop, nodep, in_portp, out_portp, outScslMap);
}

Status_t
sm_routing_func_select_scsc_map(Topology_t *topop, Node_t *switchp, int getSecondary, int *numBlocks, STL_SCSC_MULTISET** scscmap)
{
	int i;
	Port_t * portp = NULL;
	STL_SCSC_MULTISET *scsc=NULL;
	int portToSet = 0;
	int needsSet = 0;
	STL_SCSCMAP *scscTmp= NULL;

	*numBlocks = 0;

	if ((topology_passcount && !topology_switch_port_changes && !sm_config.forceAttributeRewrite) || getSecondary)
		return VSTATUS_OK;

	if (vs_pool_alloc(&sm_pool, sizeof(STL_SCSC_MULTISET), (void *) &scsc) != VSTATUS_OK) {
		return VSTATUS_BAD;
	}

	memset(scsc, 0, sizeof(STL_SCSC_MULTISET));

	// TBD: Fattree is simple 1:1 mapping.
	// leaving in as test vehicle but may remove later.
	for (i=0; i<STL_MAX_SCS; i++) {
		scsc->SCSCMap.SCSCMap[i].SC = i;
	}

	for_all_physical_ports(switchp, portp) {
		if (!sm_valid_port(portp) || portp->state <= IB_PORT_DOWN) continue;

		needsSet = !portp->portData->current.scsc ||  sm_config.forceAttributeRewrite;
		if (!needsSet) {
			for (i=1; i<=switchp->nodeInfo.NumPorts; i++) {
				scscTmp = sm_lookupPortDataSCSCMap(portp, i-1, 0);
				if (!scscTmp || (memcmp((void *)&scsc->SCSCMap, (void *)scscTmp, sizeof(STL_SCSCMAP)) != 0)) {
					needsSet = 1;
					break;
				}
			}
		}

		if (needsSet) {
			StlAddPortToPortMask(scsc->IngressPortMask, portp->index);
			portToSet = 1;
		}
	}
	
	if (portToSet) {
		// Set entire table for any ingress port needing a set
		for (i=1; i<=switchp->nodeInfo.NumPorts; i++)
			StlAddPortToPortMask(scsc->EgressPortMask, i);

		*numBlocks = 1;
		*scscmap = scsc;

	} else {
		(void) vs_pool_free(&sm_pool, scsc);
	}

	return VSTATUS_OK;
}

Status_t
sm_routing_func_select_scvl_map_fixedmap(Topology_t *topop, Node_t *nodep,
    Port_t *in_portp, Port_t *out_portp, STL_SCVLMAP *outScvlMap)
{
    Qos_t *qos = sm_get_qos(out_portp->portData->vl1);

    memcpy(outScvlMap, &qos->scvl, sizeof(STL_SCVLMAP));
    return VSTATUS_OK;
}

Status_t
sm_routing_func_select_sitscvlt_map_fixedmap(Topology_t *topop, Node_t *switchp,
    Port_t *in_portp, Port_t *out_portp, int *numBlocks, STL_SIT_SCVLTMAP_MULTISET **outSitScvltMap)
{
    Qos_t *qos;
	boolean portMaskSet = 0;
	Status_t status = VSTATUS_OK;
	STL_SIT_SCVLTMAP_MULTISET *sitScvltMap = NULL;
	uint64_t portMaskLen = sizeof(STL_PORTMASK) * STL_MAX_PORTMASK;

	if (SM_IS_INVALID_VL_CAP(out_portp->index, out_portp->portData->vl1)) {
		// WORKAROUND: Diagnostic enhancements to help debug credit loss issues
		IB_LOG_WARN_FMT(__func__,
			"Invalid VL Cap for egress port[%d"FMT_PN":%s] of node %s, nodeGuid "FMT_U64
			", updating from %d to %d.", out_portp->index, sm_GetLogPortName(out_portp),
			StlPortStateToText(out_portp->state), sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID,
			out_portp->portData->vl1, sm_config.operationalVLs);

		out_portp->portData->vl1 = sm_config.operationalVLs;
	} else {
		if (sm_config.sm_debug_perf > 2) {
			IB_LOG_INFINI_INFO_FMT(__func__,
				"Using VL Cap %d for egress port[%d"FMT_PN":%s] of node %s, nodeGuid "FMT_U64,
				out_portp->portData->vl1, out_portp->index, sm_GetLogPortName(out_portp),
				StlPortStateToText(out_portp->state), sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID);
		}
	}

    qos = sm_get_qos(out_portp->portData->vl1);

	*numBlocks = 0;
	if (vs_pool_alloc(&sm_pool, sizeof(STL_SIT_SCVLTMAP_MULTISET), (void *) &sitScvltMap) != VSTATUS_OK) {
		return VSTATUS_BAD;
	}

	memset(sitScvltMap, 0, sizeof(STL_SIT_SCVLTMAP_MULTISET));
    memcpy(sitScvltMap->SitSC2VLtMap, &qos->sitscvlt.SitSC2VLtMap, sizeof(sitScvltMap->SitSC2VLtMap));
	memset(sitScvltMap->IngressPortMask, 0, portMaskLen);
	memset(sitScvltMap->EgressPortMask, 0, portMaskLen);

	// Check whether input port is an ingress port
	if (in_portp->portData->scscMapInfo.scscMapIngressPort) {
		StlAddPortToPortMask(sitScvltMap->IngressPortMask, in_portp->index);

		// Check whether the output port is an egress port
		if (sm_lookupPortDataSCSCMap(in_portp, out_portp->index - 1, 0)) {
			portMaskSet = 1;
			StlAddPortToPortMask(sitScvltMap->EgressPortMask, out_portp->index);
		}
	}

	if (portMaskSet == 0) {
		status = VSTATUS_MISMATCH;
		(void)vs_pool_free(&sm_pool, sitScvltMap);

		IB_LOG_WARN_FMT(__func__,"Port mask not set for Switch %s: ingress "FMT_STL_PORT" egress "FMT_STL_PORT,
			sm_nodeDescString(switchp), STL_PORT_PRINTARGS(in_portp), STL_PORT_PRINTARGS(out_portp));
	} else {
		*numBlocks = 1;
		*outSitScvltMap = sitScvltMap;
	}

	return status;
}

Status_t
sm_routing_func_select_vlvf_map(Topology_t *topop, Node_t *nodep, Port_t *portp, VlVfMap_t * vlvfmap)
{
    return sm_select_vlvf_map(topop, nodep, portp, vlvfmap);
}

Status_t
sm_routing_func_select_vlbw_map(Topology_t *topop, Node_t *nodep, Port_t *portp, VlBwMap_t * vlbwmap)
{
    Qos_t *qos = sm_get_qos(portp->portData->vl1);

    memcpy(vlbwmap, &qos->vlBandwidth, sizeof(VlBwMap_t));
    return VSTATUS_OK;
}

Status_t
sm_routing_func_select_scvlr_map(Topology_t *topop, uint8_t vlCap, STL_SCVLMAP *outScvlMap)
{
    return sm_select_scvlr_map(topop, vlCap, outScvlMap);
}

Status_t
sm_routing_func_fill_stl_vlarb_table(Topology_t *topop, Node_t *nodep, Port_t *portp, PortDataVLArb* arbp)
{
    return sm_fill_stl_vlarb_table(topop, nodep, portp, arbp);
}

Status_t
sm_routing_func_select_path_lids(Topology_t *topop, Port_t *srcPortp, STL_LID slid, Port_t *dstPortp,
	STL_LID dlid, STL_LID *outSrcLids, uint8_t *outSrcLen, STL_LID *outDstLids, uint8_t *outDstLen)
{
	return sm_select_path_lids(topop, srcPortp, slid, dstPortp, dlid, outSrcLids, outSrcLen, outDstLids, outDstLen);
}

Status_t
sm_routing_func_process_swIdx_change_noop(Topology_t * topop, int old_idx, int new_idx, int last_idx)
{
	return VSTATUS_OK;
}

//===========================================================================//
// Downstream portenable bitmap for Congestion Exchange
// If allPorts is set, the same downstream portenable bitmap is valid for all switch ports
// in portmask. For shortest path, downstream will be zero.  Topology data needed to
// determine whether or not downstream congestion will be used for other routing algorithms.
//
boolean
sm_routing_func_fill_stl_downstream_portmap(Topology_t *topop, Node_t *nodep, uint8_t portIndex, STL_PORTMASK *dsportmap, STL_PORTMASK *portmask, boolean *allPorts)
{
	int 	i;
	Port_t 	*oportp = NULL;

	*allPorts = 1;
	memset((void*)dsportmap, 0, sizeof(STL_PORTMASK) * STL_MAX_PORTMASK);
	memset((void*)portmask, 0, sizeof(STL_PORTMASK) * STL_MAX_PORTMASK);

	for (i = 1; i <= nodep->nodeInfo.NumPorts; i++) {
		oportp = sm_get_port(nodep, i);
		if (!sm_valid_port(oportp)) continue;
		StlAddPortToPortMask(portmask, i); // set port mask for which dsportmap applies.
	}
	if (sm_config.cong_exchange.debug) {
		IB_LOG_INFINI_INFO_FMT(__func__, "Switch %s port %d: allPorts:%d",
			sm_nodeDescString(nodep), portIndex, (int)*allPorts);
	}
	// Downstream not supported in default routing mode
	return 0;
}

boolean
sm_routing_func_fill_stl_switch_congestion_exchange(Topology_t *topop, Node_t *nodep, uint8_t portIndex,
                                                    STL_SWITCH_CONG_EXG_BLK *ceb, STL_PORTMASK *portMask, boolean *allPorts) 
{
    uint16_t incr;
    int i, thresholdCap;

    memset((void *)ceb, 0, sizeof(STL_SWITCH_CONG_EXG_BLK));
    if (!sm_config.cong_exchange.enable) {
        // set to 0. Need to send SMPs as SM might have restarted with
        // congestion exchange feature disabled with an active fabric.
        for (i = 1; i <= nodep->nodeInfo.NumPorts; i++) {
            StlAddPortToPortMask(portMask, i); // set port mask for which ds portmap applies.
        }
        *allPorts = 1;
        return;
    }

    ceb->RemoteWeight = sm_config.cong_exchange.remote_weight;
    ceb->u.s.RemoteBias = sm_config.cong_exchange.remote_shift_bias;
    ceb->LocalWeight = sm_config.cong_exchange.local_weight;
    ceb->u.s.LocalBias = sm_config.cong_exchange.local_shift_bias;
    ceb->u.s.UseMaxBias = sm_config.cong_exchange.use_max_bias;
    ceb->u.s.UseMaxTbuf = sm_config.cong_exchange.use_max_tbuf;

    if (sm_config.cong_exchange.local_cong_thr_method == STL_LINEAR_SCALE) {
        // percentage increment for each entry. FW translates to a number.
        incr = nodep->switchInfo.CongestionThresholdCap ? (100 / nodep->switchInfo.CongestionThresholdCap) : CONG_TABLE_ENTRY_INCR;
        thresholdCap = nodep->switchInfo.CongestionThresholdCap ? nodep->switchInfo.CongestionThresholdCap : STL_NUM_CONG_TABLE_ENTRIES;
        for (i = 0; i < thresholdCap; i++)
            ceb->LocalThreshold[i].s.Entry = incr * (i + 1);
    } else {
        if (sm_config.cong_exchange.debug) {
            IB_LOG_INFINI_INFO_FMT(__func__, "Switch node %s guid " FMT_U64 " unsupported local cong thr method parameter",
                                   sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID);
        }
    }

    if (sm_config.cong_exchange.remote_cong_thr_method == STL_LINEAR_SCALE) {
        // percentage increment for each entry. FW translates to a number.
        incr = nodep->switchInfo.CongestionThresholdCap ? (100 / nodep->switchInfo.CongestionThresholdCap) : CONG_TABLE_ENTRY_INCR;
        thresholdCap = nodep->switchInfo.CongestionThresholdCap ? nodep->switchInfo.CongestionThresholdCap : STL_NUM_CONG_TABLE_ENTRIES;
        for (i = 0; i < thresholdCap; i++)
            ceb->RemoteThreshold[i] = incr * (i + 1);
    } else {
        if (sm_config.cong_exchange.debug) {
            IB_LOG_INFINI_INFO_FMT(__func__, "Switch node %s guid " FMT_U64 " unsupported remote cong thr method parameter",
                                   sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID);
        }
    }
    // Get downstream ports (dependent on routing implementation).
    // If fill successful, enable the feature based on config data.
    if (sm_topop->routingModule->funcs.fill_stl_downstream_portmap(sm_topop, nodep, portIndex, ceb->DownstreamPortEnable, portMask, allPorts)) {
        ceb->u.s.DownstreamEnable = sm_config.cong_exchange.downstream_enable;
        ceb->u.s.DownstreamBias = sm_config.cong_exchange.downstream_shift_bias;
        ceb->DownstreamWeight = sm_config.cong_exchange.downstream_weight;
    }
    return 0;
}

boolean
sm_routing_func_fill_stl_switch_telemetry_exchange(Topology_t *topop, Node_t *nodep, uint8_t portIndex,
	STL_SWITCH_TELEM_EXG_CONFIG *tec, STL_SWITCH_TELEM_EXG_TX_PORT_BLK *teb, STL_PORTMASK *portmask, boolean *allPorts,
	STL_PORT_INFO_EXTENSION *pie)
{
	int 	i, c;
	Port_t 	*oportp = NULL;

	*allPorts = 1;
	memset((void*)portmask, 0, sizeof(STL_PORTMASK) * STL_MAX_PORTMASK);
	memset((void*)tec, 0, sizeof(STL_SWITCH_TELEM_EXG_CONFIG));
	memset((void*)teb, 0, sizeof(STL_SWITCH_TELEM_EXG_TX_PORT_BLK));

	/* Populate the port mask */
	for (i = 1; i <= nodep->nodeInfo.NumPorts; i++) {
		oportp = sm_get_port(nodep, i);
		if (!sm_valid_port(oportp)) continue;
		StlAddPortToPortMask(portmask, i); // set port mask for which telemetry applies.
	}

	/* 
	 * Populate default values for telemetry downstream.
	 *
	 * CSR DWNSTRM_PORT_ENB:
	 * These CSRs define which downstream ports contribute to the telemetry calculations
	 * for a coordinate. Two registers are required to cover all ninety-six ports for each
	 * coordinate (there are a total of 3 coordinates).
	 *
	 * Default value for this CSR is zeros.  The run-time topology algorithm will
	 * initialize this CSR with the appropriate values:
	 * 		tec->DownstreamPortEnable[].Low.s.DwnstrmPortEnb1Lo
	 * 		tec->DownstreamPortEnable[].High.s.DwnstrmPortEnb1Hi
	 */


	/*
	 * Populate default values for the configurable average & scaling period of the
	 * coordinates.
	 * 
	 * CSR CFG_AR_CFLIT_INJECTION:
	 * Configurable average & scaling period for, and per, coordinates one through three.
	 * This is effectively the timescale of a filter applied to the congestion sensing
	 * logic. The telemetry values are integrated during this period. An updated value
	 * for telemetry is provided at the end of this period. The parameter TELEM_PD_MAX
	 * determines the width of these fields.
	 *
	 * There is no need for these values to match or for their phases to be aligned.
	 * Only a single coordinate is used by any tport, so alignment between coordinates
	 * has no effect.
	 *
	 * A value of zero means the counter stops: no telemetry is generated for this coordinate.
	 *
	 * The minimum non-zero value is 20, based on the number of clocks to send all coordinates’
	 * telemetry on the Ring. Hardware shall enforce this by treating any value between 1 and 19
	 * as 20, conforming to the Ring interface definition and implementing a Distance mode
	 * condition for these SPC flits.
	 *
	 * The recommended values are 1000 decimal when telemetry is in use. This provides updated
	 * telemetry values every 0.62us, with easy conversion to percentage of time spent congested.
	 * The values should be a multiple of the credit return period, TPORT_Credit_Return_Timer.
	 * Values smaller than 1000 decimal would provide lower latency to inform FGAR decisions of
	 * next-hop congestion, but at the cost of increasing the noise of the measurements.
	 *
	 * Default value for this CSR is zeros.  The run-time topology algorithm will
	 * initialize this CSR with the appropriate values:
	 * 		tec->ConfigurableAverageScalingPeriod.s.ArPeriod1
	 * 		tec->ConfigurableAverageScalingPeriod.s.ArPeriod2
	 * 		tec->ConfigurableAverageScalingPeriod.s.ArPeriod3
	 */


	/* 
	 * Populate default values for the scaling threshold of the coordinates.
	 *
	 * CSR SCALING_THRESHOLD_ARRAY:
	 * Each of these CSRs is array of five registers with three scaling threshold fields
	 * per register.  These thresholds are associated with each of the coordinates.
	 *
	 * Default value for this CSR is zeros.  The run-time topology algorithm will
	 * initialize this CSR with the appropriate values:
	 *		tec->ScaleThreshCoord[].ScaleThresh[].s.ScaleThreshAC1
	 *		tec->ScaleThreshCoord[].ScaleThresh[].s.ScaleThreshBC1
	 *		tec->ScaleThreshCoord[].ScaleThresh[].s.ScaleThreshCC1
	 */


	/*
	 * Populate default values into switch telemetry exchange TxPort block
	 *
	 * CSR TPORT_ADPM_VL2TVL:
	 *
	 * General tport configuration.
	 *
	 * Map congestion information from each data receive transmit lane (VL_t) to its telemetry-enabled
	 * VL (TVL) to participate in generation of transmit telemetry values.  The map is also used for
	 * receive telemetry. Multiple VL_t’s may map to a given TVL.  Each field is a bitmap per TVL to
	 * receive from each VL_t; the value 1 in the bitmap means the VL is included in the TVL.
	 *
	 * The configuration of this CSR must be aligned with the rport VL_r to TVL map.
	 *
	 * The reset value is an example of configuring one TVL per Service Level (SL)
	 * with 2 VLs per SL. It maps VL_t 0,1 to TVL0, VL_t 2,3 to TVL1, VL_t 4,5 to TVL2. VL_t’s 6 and 7
	 * have no congestion information, as would be expected for static routing or multicast.
	 *
	 * VL_t 15 does not experience congestion because it has absolute priority over the data VLs. It’s
	 * also not used for adaptive routing.
	 *
	 * The run-time topology algorithm will initialize this CSR with the appropriate values:
	 * [47:40] vl2tvl_sel5:		Bit vector enabling each data VL into TVL5 (Default is reset value of 0x0)
	 * [39:32] vl2tvl_sel4:		Bit vector enabling each data VL into TVL4 (Default is reset value of 0x0)
	 * [31:24] vl2tvl_sel3:		Bit vector enabling each data VL into TVL3 (Default is reset value of 0x0)
	 * [23:16] vl2tvl_sel2:		Bit vector enabling each data VL into TVL2 (Default is reset value of 0x30)
	 * [15:8] vl2tvl_sel1:		Bit vector enabling each data VL into TVL1 (Default is reset value of 0xC)
	 * [7:0] vl2tvl_sel0:		Bit vector enabling each data VL into TVL0 (Default is reset value of 0x3)
	 */

	teb->Vlt2TvlSel.s.Vlt2TvlSel0 = 0x03;
	teb->Vlt2TvlSel.s.Vlt2TvlSel1 = 0x0c;
	teb->Vlt2TvlSel.s.Vlt2TvlSel2 = 0x30;
	teb->Vlt2TvlSel.s.Vlt2TvlSel3 = 0x00;
	teb->Vlt2TvlSel.s.Vlt2TvlSel4 = 0x00;
	teb->Vlt2TvlSel.s.Vlt2TvlSel5 = 0x00;


	/* 
	 * Populate default values into switch telemetry exchange VL to TVL map for oport congestion logic.
	 *
	 * CSR SEL_CFG_VL2TVL:
	 *
	 * VL to TVL map for oport congestion logic.
	 *
	 * Configuration Register to map the data receive virtual lane (VL_r) of a packet to
	 * its telemetry-enabled VL (TVL) congestion data, per port. Valid TVLs are 0-5.
	 * Configuration value 7 means no congestion information is available, produce a
	 * congestion value of 0 instead of any TVL table value. (Configuration value 7 is
	 * used for static routing only, so only one port option exists and the congestion
	 * calculation is not used.) Configuration value 6 has no meaning, but RTL should
	 * treat it like configuration value 7, producing a congestion value of 0.
	 *
	 * The configuration of this CSR must be aligned with the tport VL_t to TVL map.
	 *
	 * The reset value is an example of configuring one TVL per Service Level (SL) with 2
	 * VLs per SL. It maps VL_r 0,1 to TVL0, VL_r 2,3 to TVL1, VL_r 4,5 to TVL2. VL_r’s 6
	 * and 7 have no congestion information, as would be expected for static routing or
	 * multicast.
	 *
	 * VL_r 15 does not experience congestion because it has absolute priority over the data
	 * VLs. A packet with VL_r 15 shall bypass the logic of this CSR and produce a congestion
	 * value of 0 for the SEL weighting logic.
	 *
	 * This CSR must be addressed in the parent port.
	 *
	 * The run-time topology algorithm will initialize this CSR with the appropriate values:
	 * [30:28] vl7_tvl:	Use this TVL for congestion information for VL7 (Default is hardware reset value of 0x7)
	 * [26:24] vl6_tvl:	Use this TVL for congestion information for VL6 (Default is hardware reset value of 0x7)
	 * [22:20] vl5_tvl:	Use this TVL for congestion information for VL5 (Default is hardware reset value of 0x2)
	 * [18:16] vl4_tvl:	Use this TVL for congestion information for VL4 (Default is hardware reset value of 0x2)
	 * [14:12] vl3_tvl:	Use this TVL for congestion information for VL3 (Default is hardware reset value of 0x1)
	 * [10:8] vl2_tvl:	Use this TVL for congestion information for VL2 (Default is hardware reset value of 0x1)
	 * [6:4] vl1_tvl:	Use this TVL for congestion information for VL1 (Default is hardware reset value of 0x0)
	 * [2:0] vl0_tvl:	Use this TVL for congestion information for VL0 (Default is hardware reset value of 0x0)
	 */

	teb->Vlr2TvlMap.s.Vlr0Tvl = 0x0;
	teb->Vlr2TvlMap.s.Vlr1Tvl = 0x0;
	teb->Vlr2TvlMap.s.Vlr2Tvl = 0x1;
	teb->Vlr2TvlMap.s.Vlr3Tvl = 0x1;
	teb->Vlr2TvlMap.s.Vlr4Tvl = 0x2;
	teb->Vlr2TvlMap.s.Vlr5Tvl = 0x2;
	teb->Vlr2TvlMap.s.Vlr6Tvl = 0x7;
	teb->Vlr2TvlMap.s.Vlr7Tvl = 0x7;

	/*
	 * Populate default values into each port's telemetry related portInfoExtension
	 *
	 * CSR TPORT_CFG_CTRL:
	 *
	 * General tport atomic port configuration
	 *
	 * telem_src_sel selects a per-VL congestion metric as the basis for transmitted
	 * telemetry.
	 *
	 * Reset age behavior is to increment until we reach the maximum value the packet
	 * header can carry, then drop if another switch tries to increment it. The age processing
	 * may be disabled in a port connected to an HFI because no further switch hops are
	 * possible.
	 *
	 * The run-time topology algorithm will initialize this CSR with the appropriate values:
	 * [13] drop_en_age: 1 to enable dropping a packet with excess age value (Default is hardware reset value of 0x1)
	 * [12] inc_en_age: 1 to enable incrementing the age value (Default is hardware reset value of 0x1)
	 * [10:8] max_age: Maximum value of output age value in packet header.
	 *                 If increment would exceed this, do not increment. (Default is hardware reset value of 0x7)
	 * [4] telem_src_sel: 0 = PortXmit_VL#_Wait_Cnt, 1 = PortXmitCsgTime_VL#_Cnt (Default is hardware reset value of 0x0)
	 * [1:0] coord: Coordinate number on the Ring corresponding to this port, for Tx telemetry extraction. Coordinates 1-3 are
	 *              distributed on the Ring; 0 means no telemetry on this port. Value 0 functions:
	 *              Tx: Do not send telemetry from this port.
	 *              Rx: Apply the value 0 to all TVLs in place of receiving a telemetry flit. This 0 replaces the incoming telemetry
	 *              value per TVL. Then tport merges this with the other congestion information normally (also per TVL).
	 *              (Default is hardware reset value of 0x1)
	 */
	if (pie) {
		pie->TelemSrcSel.s.DropEnAge = 0x1;
		pie->TelemSrcSel.s.IncEnAge = 0x1;
		pie->TelemSrcSel.s.MaxAge = 0x7;
		pie->TelemSrcSel.s.TelemSrcSel = 0x0;
		pie->TelemSrcSel.s.Coord = 0x1;
	}

	if (sm_config.telem_exchange.debug) {
		IB_LOG_INFINI_INFO_FMT(__func__, "Switch %s port %d: allPorts:%d",
			sm_nodeDescString(nodep), portIndex, (int)*allPorts);
	}
	return 0;
}

int
sm_routing_func_check_switch_path_change(Topology_t * oldtp, Topology_t * newtp, Node_t *switchp)
{
	/* PR 115770. If there is any switch cost change, we recompute full LFT for all switches.
	 * Just checking cost/path of this switch to other switches is not fully reliable.
	 * This is because there may be multiple paths between switches with same cost
	 * and routes are distributed over these paths. The cost/path matrix stores only one best
	 * cost and path - so if one of the paths is not possible, just checking cost/path
	 * matrix may not tell us that there may be changes somewhere along one of the paths.
	 *
	 */
	if (topology_cost_path_changes)
		return 1;

	return 0;
}

boolean
sm_routing_func_needs_routing_recalc_false(Topology_t * topop, Node_t * nodep)
{
	return 0;
}

boolean
sm_routing_func_needs_routing_recalc_true(Topology_t * topop, Node_t * nodep)
{
	return 1;
}

boolean
sm_routing_func_needs_lft_recalc(Topology_t * topop, Node_t * nodep)
{
	return !routing_recalculated && !nodep->routingRecalculated;
}

boolean
sm_routing_func_do_spine_check(Topology_t * topop, Node_t * switchp)
{
	return sm_config.spine_first_routing && switchp->internalLinks;
}

Status_t
sm_routing_func_write_minimal_lft_blocks(Topology_t * topop, Node_t * switchp, SmpAddr_t * addr)
{
	return sm_write_minimal_lft_blocks(topop, switchp, addr);
}

Status_t
sm_routing_func_write_full_lfts_LR(Topology_t * topop, SwitchList_t * swlist, int rebalance)
{
	if (sm_adaptiveRouting.enable &&
		sm_adaptiveRouting.fineGrained)
		return sm_write_full_lfts_by_block_sdr_fgar(topop, swlist, rebalance);
	return sm_write_full_lfts_by_block_LR(topop, swlist, rebalance);
}

Status_t
sm_routing_func_route_old_switch(Topology_t *src_topop, Topology_t *dst_topop, Node_t *nodep)
{
	return sm_routing_route_old_switch(src_topop, dst_topop, nodep);
}

boolean
sm_routing_func_handle_fabric_change(Topology_t *topop, Node_t *oldSwitchp, Node_t *switchp)
{
	Port_t*	portp = NULL;
	int port;

	for (port= bitset_find_first_one(&switchp->initPorts); port >=0;
		 port= bitset_find_next_one(&switchp->initPorts, port+1)) {

		portp = sm_get_port(switchp, port);
		if (!sm_valid_port(portp)) continue;

		if (portp->portData->isIsl)
			// New ISL coming up
			return 1;

		if (bitset_test(&oldSwitchp->activePorts, port)) {
			// If it was active, check to see if it was an ISL
			portp = sm_get_port(oldSwitchp, port);
			if (!sm_valid_port(portp) || portp->portData->isIsl)
				// Moved from switch port to HFI
				return 1;
		}
	}

	if (!bitset_equal(&oldSwitchp->activePorts, &switchp->activePorts)) {
		for (port= bitset_find_first_one(&oldSwitchp->activePorts); port >=0;
			 port= bitset_find_next_one(&oldSwitchp->activePorts, port+1)) {
			if (bitset_test(&switchp->activePorts, port)) continue;

			portp = sm_get_port(oldSwitchp, port);
			if (!sm_valid_port(portp)) continue;

			if (portp->portData->isIsl)
				// Lost an ISL
				return 1;
		}
	}

	return 0;
}

Status_t
sm_routing_func_update_bw(RoutingModule_t *rm, VirtualFabrics_t *VirtualFabrics)
{
	return sm_update_bw(rm, VirtualFabrics);
}

Status_t
sm_routing_func_assign_scs_to_sls_fixedmap(RoutingModule_t *rm, VirtualFabrics_t *VirtualFabrics)
{
	return sm_assign_scs_to_sls_FixedMap(rm, VirtualFabrics);
}

Status_t
sm_routing_func_assign_scs_to_sls_nonfixedmap(RoutingModule_t *rm, VirtualFabrics_t *VirtualFabrics)
{
	return sm_assign_scs_to_sls_NonFixedMap(rm, VirtualFabrics);
}

Status_t
sm_routing_func_assign_sls(RoutingModule_t *rm, VirtualFabrics_t *vfs)
{
    int noqos_base = -1;
    int noqos_resp = -1;
    int noqos_mcast = -1;
    int qos;
    Status_t ret = VSTATUS_OK;
    bitset_t usedSLs;
	int numSCs = 0;

    if (!vfs)  {
        return ret;
    }

    bitset_init(&sm_pool, &usedSLs, STL_MAX_SLS);

	if (VSTATUS_OK != (ret = _handle_preassigned_sl(rm, vfs, &usedSLs, &numSCs))) {
		goto bail;
	}

    // Now assign the unspecified SLs.
    // Assign SLs to QOSGroups in the order they appear in the config file.
    // [This provides a predictable output for users.]
    for (qos=0; qos < vfs->number_of_qos_all; qos++) {
        QosConfig_t *pQos = &vfs->qos_all[qos];

		if (VSTATUS_OK != (ret = _handle_unassigned_sl(pQos, &pQos->base_sl, &usedSLs, &noqos_base,
			0, MAX_SLS, "BaseSL", &numSCs, rm->funcs.num_routing_scs(pQos->base_sl, 0))))
			goto bail;
		if (pQos->requires_resp_sl) {
			if (VSTATUS_OK != (ret = _handle_unassigned_sl(pQos, &pQos->resp_sl, &usedSLs, &noqos_resp,
				1, STL_MAX_SLS, "RespSL", &numSCs, rm->funcs.num_routing_scs(pQos->resp_sl, 0))))
				goto bail;
		} else
		if (pQos->resp_sl == UNDEFINED_XML8) {
			pQos->resp_sl = pQos->base_sl;
        	if (sm_config.sm_debug_vf)
            	IB_LOG_INFINI_INFO_FMT_VF(pQos->name, "",
            	"Assigning RespSL to BaseSL %d", pQos->resp_sl);
		}
		if (pQos->contains_mcast && rm->funcs.mcast_isolation_required()) {
			if (VSTATUS_OK != (ret = _handle_unassigned_sl(pQos, &pQos->mcast_sl, &usedSLs,
				&noqos_mcast, 0, MAX_SLS, "MulticastSL", &numSCs,
				rm->funcs.num_routing_scs(pQos->mcast_sl, 1))))
				goto bail;
		} else if (pQos->mcast_sl == UNDEFINED_XML8) {
			pQos->mcast_sl = pQos->base_sl;
        	if (sm_config.sm_debug_vf)
            	IB_LOG_INFINI_INFO_FMT_VF(pQos->name, "",
            	"Assigning multicast SL to base SL %d", pQos->mcast_sl);
		}
    }

	// TODO: numSCs here does not take into account whether or not MulticastSLs can share
	//       the same VL, or if multicast is being overlaid onto the base. These are
	//       determined by the routing algorithm. Only side effect right now is printing
	//       the wrong information to the log. numSCs isn't used anywhere else.
    IB_LOG_INFINI_INFO_FMT(__func__, "%d QOSGroups require %d SLs and %d SCs for operation",
                           vfs->number_of_qos_all, (int)bitset_nset(&usedSLs), numSCs);

	// Retain the number of SCs/VLs required for operation of the fabric.
	sm_config.operationalVLs = numSCs;

bail:
    bitset_free(&usedSLs);
    return ret;
}

int
sm_routing_func_min_vls(void)
{
	return sm_config.min_supported_vls;
}

int
sm_routing_func_max_vls(void)
{
	return SCVLMAP_BASE;
}

int
sm_routing_func_one_routing_scs(int sl, boolean mcast_sl)
{
	return 1;
}

static void
sm_routing_func_delete_node(Node_t* nodep) {
	if (nodep->routingData) {
		vs_pool_free(&sm_pool, nodep->routingData);
		nodep->routingData = NULL;
	}
}

int
sm_routing_func_no_oversubscribe(int sl, boolean mcast_sl)
{
	return 0;
}

Status_t
sm_routing_func_process_xml_config_noop(void)
{
        return VSTATUS_OK;
}

static __inline__ void
_is_route_last(Node_t * nodep)
{
	Port_t* portp;
	int dgIdx;

	if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH)
		return;

	if (strlen(sm_config.ftreeRouting.routeLast.member) == 0)
		return;

	dgIdx = sm_config.ftreeRouting.routeLast.dg_index;
	if (dgIdx == -1) {
		IB_LOG_ERROR_FMT(__func__, "FatTreeTopology has undefined RoutingLast device group %s",
							sm_config.ftreeRouting.routeLast.member);
		IB_FATAL_ERROR_NODUMP("FM cannot continue.");
		return;
	}

	for_all_physical_ports(nodep, portp) {
		if (!sm_valid_port(portp) || portp->state <= IB_PORT_DOWN)
			continue;

		// is it a member of the route last device group
		if (bitset_test(&portp->portData->dgMember, dgIdx)) {
			nodep->skipBalance = 1;
			return;
		}
	}
}

static __inline__ int
_is_core(Node_t* switchp) {

	Port_t* portp;
	int dgIdx = sm_config.ftreeRouting.coreSwitches.dg_index;

	if (dgIdx < 0) {
		IB_LOG_ERROR_FMT(__func__, "FatTreeTopology has undefined CoreSwitches device group %s",
						sm_config.ftreeRouting.coreSwitches.member);
		IB_FATAL_ERROR_NODUMP("FM cannot continue.");
		return 0;
	}

	// get switch cport
	portp = sm_get_port(switchp, 0);
	if (!sm_valid_port(portp) || portp->state <= IB_PORT_DOWN)
		return 0;

	// is it a member of the root/core switches?
	if (!bitset_test(&portp->portData->dgMember, dgIdx))
		return 0;

	return 1;
}

static __inline__ void
_incr_trunk_count(Node_t* switchp, Port_t* swportp, int *trunkCnt, uint8_t *trunkGrpCnt, uint32_t *trunkGrpNode) {
	int i;
	int cnt = *trunkCnt;

	for (i=0; i<cnt; i++) {
		if (trunkGrpNode[i] == swportp->nodeno) {
			trunkGrpCnt[i]++;
			break;
		}
	}
	if (i==cnt) {
		trunkGrpNode[cnt] = swportp->nodeno;
		trunkGrpCnt[cnt] = 1;
		*trunkCnt = ++cnt;
	}

	return;
}

static __inline__ void
_set_trunk_count(Node_t* switchp, int trunkCnt, uint8_t *trunkGrpCnt) {
	int i;

	// use max trunk count, ISLs may be down
	switchp->uplinkTrunkCnt = trunkGrpCnt[0];
	for (i=1; i<trunkCnt; i++) {
		if (trunkGrpCnt[i] > switchp->uplinkTrunkCnt) {
			switchp->uplinkTrunkCnt = trunkGrpCnt[i];
		}
	}
}

int rebalanceGoodSweep = 0;

static void
validateTier(Topology_t *topop, Node_t *switchp) {

	if (rebalanceGoodSweep)
		return;

	Node_t	*oldSwitchp = switchp->old;
	if (!oldSwitchp) {
		oldSwitchp = sm_find_guid(&old_topology, switchp->nodeInfo.NodeGUID);
	}

	if (!oldSwitchp)
		return;

	if (switchp->tier != oldSwitchp->tier) {
		// tier change, force a rebalance
		rebalanceGoodSweep = 1;
	}
}

//
// Enqueues the specified node into the topology tier lists.
//
static void
_switch_enqueue(Topology_t * topop, Node_t * nodep, int tier, int checkName, int discoveryOrder)
{
	Node_t *prevNodep = NULL;
	Node_t *curNodep = NULL;
	char *nodeDesc = sm_nodeDescString(nodep);
	int prefixLen = -1;
	int c, suffixNum, curSuffixNum;
	char *endptr = NULL;

	if (tier<0) tier=0;

	nodep->tier = tier + 1;
	nodep->group.primary.classIndex = sm_get_hlid_class(topop, nodep->tier);

	if (nodep->tier < topop->minTier)
		topop->minTier = nodep->tier;
	if (nodep->tier > topop->maxTier)
		topop->maxTier = nodep->tier;

	if (topop->tier_head[tier] == NULL) {
		nodep->sw_next = NULL;
		nodep->sw_prev = NULL;
		topop->tier_head[tier] = nodep;
		topop->tier_tail[tier] = nodep;
		return;
	}

	if (discoveryOrder) {
		// tail[tier]
		nodep->sw_next = NULL;
		nodep->sw_prev = topop->tier_tail[tier];
		topop->tier_tail[tier]->sw_next = nodep;
		topop->tier_tail[tier] = nodep;
		return;
	}

	if (checkName) {
		for (c = 0; c < strlen(nodeDesc); c++) {
			if ((nodeDesc[c] >= '0') && (nodeDesc[c] <= '9')) {
				if (c > 0) {
					prefixLen = c;
					suffixNum = strtoul(nodeDesc + prefixLen, NULL, 10);
					break;
				}
			}
		}
	}

	if (prefixLen > -1) {
		curNodep = topop->tier_head[tier];
		while (curNodep && (strncmp(sm_nodeDescString(curNodep), nodeDesc, prefixLen) < 0)) {
			prevNodep = curNodep;
			curNodep = curNodep->sw_next;
		}

		while (curNodep && (strncmp(sm_nodeDescString(curNodep), nodeDesc, prefixLen) == 0)) {
			curSuffixNum = strtoul(sm_nodeDescString(curNodep) + prefixLen, &endptr, 10);

			if (endptr == sm_nodeDescString(curNodep) + prefixLen) {
				// alpha prefix of node inserted is subset of curNodep alpha prefix.
				break;
			}

			if (suffixNum < curSuffixNum)
				break;

			prevNodep = curNodep;
			curNodep = curNodep->sw_next;
		}

	} else {
		curNodep = topop->tier_head[tier];
		while (curNodep && (strcmp(sm_nodeDescString(curNodep), sm_nodeDescString(nodep)) < 0)) {
			prevNodep = curNodep;
			curNodep = curNodep->sw_next;
		}
	}

	if (!prevNodep) {
		// head[tier]
		nodep->sw_prev = NULL;
		nodep->sw_next = topop->tier_head[tier];
		topop->tier_head[tier]->sw_prev = nodep;
		topop->tier_head[tier] = nodep;

	} else if (!curNodep) {
		// tail[tier]
		nodep->sw_next = NULL;
		nodep->sw_prev = topop->tier_tail[tier];
		topop->tier_tail[tier]->sw_next = nodep;
		topop->tier_tail[tier] = nodep;
	} else {
		// insert
		nodep->sw_next = prevNodep->sw_next;
		nodep->sw_prev = curNodep->sw_prev;
		curNodep->sw_prev = nodep;
		prevNodep->sw_next = nodep;
	}
}

static void
dump_fattree_switches_personalities(Topology_t * topop)
{
	int t;
	Port_t	*swportp, *nextPortp;
	Node_t	*switchp, *nextNodep;

	for (t=sm_rt_dscvy_config.Fattree.tierCount-1; t>=0; t--) {
		// Process fattree info of all switches
		for_all_tier_switches(topop, switchp, t) {
			// Process fattree info of the switch ports
			for_all_physical_ports(switchp, swportp) {
				if (!sm_valid_port(swportp) || swportp->state <= IB_PORT_DOWN)
					continue;

				// Check neighbor node
				nextNodep = sm_find_node(topop, swportp->nodeno);
				if (!nextNodep) continue;

				nextPortp = sm_get_port(nextNodep, swportp->portno);
				if (!sm_valid_port(nextPortp) || nextPortp->state <= IB_PORT_DOWN)
					continue;

				if (nextNodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {
					IB_LOG_INFINI_INFO_FMT(__func__, "SW:%s,%d,%s,%d"FMT_PN",%s <-> SW:%s,%d,%s,%d"FMT_PN",%s",
						sm_nodeDescString(switchp), switchp->tier, StlChipPersonalityToText(switchp->personality),
						swportp->index, sm_GetLogPortName(swportp), StlPortPersonalityToText(swportp->portData->personality),
						sm_nodeDescString(nextNodep), nextNodep->tier, StlChipPersonalityToText(nextNodep->personality),
						nextPortp->index, sm_GetLogPortName(nextPortp), StlPortPersonalityToText(nextPortp->portData->personality));
				} else {
					IB_LOG_INFINI_INFO_FMT(__func__, "SW:%s,%d,%s,%d"FMT_PN",%s <-> HFI:%s,%d"FMT_PN,
						sm_nodeDescString(switchp), switchp->tier, StlChipPersonalityToText(switchp->personality),
						swportp->index, sm_GetLogPortName(swportp), StlPortPersonalityToText(swportp->portData->personality),
						sm_nodeDescString(nextNodep), nextPortp->index, sm_GetLogPortName(nextPortp));
				}
			}
		}
	}
}

Status_t
sm_routing_func_fattree_post_process_discovery(Topology_t *topop, Status_t discoveryStatus, void *context)
{
	Node_t		*switchp, *nodep;
	Port_t		*swportp, *remotePortp;
	bitset_t	processedSwitches;
	uint8_t		trunkGrpCnt[255];
	uint32_t	trunkGrpNode[255];
	int			trunkCnt, i, t;

	memset(trunkGrpCnt,0,sizeof(trunkGrpCnt));
	if (topop->num_sws == 0) {
		return VSTATUS_OK;
	}

	if (!bitset_init(&sm_pool, &processedSwitches, bitset_find_last_one(&new_switchesInUse)+1)) {
		IB_LOG_ERROR0("No memory error.");
		return VSTATUS_BAD;
	}

	// check for ca route last
	if (strlen(sm_config.ftreeRouting.routeLast.member)) {
		for_all_ca_nodes(topop, nodep) {
			_is_route_last(nodep);
		}
	}

	// init topop.MinTier to max value so Enqueue functions below can update properly
	topop->minTier = sm_rt_dscvy_config.Fattree.tierCount;

	// HFIs at lowest tier in fat tree, easier to process
	if (sm_rt_dscvy_config.Fattree.fis_on_same_tier) {
		for_all_switch_nodes(topop, switchp) {
			// find tier0 switches
			for_all_physical_ports(switchp, swportp) {
				if (!sm_valid_port(swportp) ||
					swportp->state <= IB_PORT_DOWN) continue;
				nodep = sm_find_node(topop, swportp->nodeno);
				if (!nodep) continue;
				if (nodep->nodeInfo.NodeType == NI_TYPE_CA) {
					swportp->portData->downlink = 1;
					if (bitset_test(&processedSwitches, switchp->swIdx)) continue;
	
					_switch_enqueue(topop, switchp, 0, 1, sm_rt_dscvy_config.Fattree.converge);
					validateTier(topop, switchp);
					bitset_set(&processedSwitches, switchp->swIdx);
				}
			}
		}

		// move up tree	
		for (t=1; t<sm_rt_dscvy_config.Fattree.tierCount; t++) {
			for_all_tier_switches(topop, switchp, t-1) {
				trunkCnt = 0;
				for_all_physical_ports(switchp, swportp) {
					if (!sm_valid_port(swportp) ||
						swportp->state <= IB_PORT_DOWN) continue;
					nodep = sm_find_node(topop, swportp->nodeno);
					if (!nodep) continue;
					if (nodep->nodeInfo.NodeType == NI_TYPE_CA) continue;
					if (!bitset_test(&processedSwitches, nodep->swIdx) ||
						(nodep->tier > switchp->tier)) {

						// port is up link
						swportp->portData->uplink = 1;
 						remotePortp=sm_find_port(topop, swportp->nodeno, swportp->portno);
						if (remotePortp)
							remotePortp->portData->downlink = 1;

						_incr_trunk_count(switchp, swportp, &trunkCnt, trunkGrpCnt, trunkGrpNode);
					}

					if (bitset_test(&processedSwitches, nodep->swIdx)) continue;

					_switch_enqueue(topop, nodep, t, 1, 0);
					validateTier(topop, switchp);
					bitset_set(&processedSwitches, nodep->swIdx);
				}

				_set_trunk_count(switchp, trunkCnt, trunkGrpCnt);
			}

			if (processedSwitches.nset_m == new_switchesInUse.nset_m) break;
		}

	} else {
		// HFIs are at various tiers of tree, more difficult to determine tree structure
		// Determine core switches from config information.
		for_all_switch_nodes(topop, switchp) {
			if (_is_core(switchp)) {
				_switch_enqueue(topop, switchp, sm_rt_dscvy_config.Fattree.tierCount-1, 0, 0);
				bitset_set(&processedSwitches, switchp->swIdx);
			}
		}
	
		// Work down from top tier that was just determined
		for (t=sm_rt_dscvy_config.Fattree.tierCount-1; t>0; t--) {
			for_all_tier_switches(topop, switchp, t) {
				trunkCnt = 0;
				for_all_physical_ports(switchp, swportp) {
					if (!sm_valid_port(swportp) ||
						swportp->state <= IB_PORT_DOWN) continue;

					nodep = sm_find_node(topop, swportp->nodeno);
					if (!nodep) continue;
					if (nodep->nodeInfo.NodeType == NI_TYPE_CA) {
						swportp->portData->downlink = 1;
 						continue;
					}

					if (!swportp->portData->uplink) {
						// Higher tier hasn't set this port to uplink, must be down
						swportp->portData->downlink = 1;
 						remotePortp=sm_find_port(topop, swportp->nodeno, swportp->portno);
						if (remotePortp)
							remotePortp->portData->uplink = 1;

					} else {
						if (nodep->tier > switchp->tier) {
							_incr_trunk_count(switchp, swportp, &trunkCnt, trunkGrpCnt, trunkGrpNode);
							continue;
						}
					}

					if (bitset_test(&processedSwitches, nodep->swIdx)) continue;

					_switch_enqueue(topop, nodep, t-1, 1, sm_rt_dscvy_config.Fattree.converge);
					bitset_set(&processedSwitches, nodep->swIdx);
				}

				if (trunkCnt) {
					_set_trunk_count(switchp, trunkCnt, trunkGrpCnt);
				}
			}
		}

		// Process lowest tier, calculating uplink trunk count
		for_all_tier_switches(topop, switchp, 0) {
			trunkCnt = 0;
			for_all_physical_ports(switchp, swportp) {
				if (!sm_valid_port(swportp) ||
					swportp->state <= IB_PORT_DOWN) continue;
				nodep = sm_find_node(topop, swportp->nodeno);
				if (!nodep) continue;
				if (nodep->nodeInfo.NodeType == NI_TYPE_CA) {
					swportp->portData->downlink = 1;
 					continue;
				}

				_incr_trunk_count(switchp, swportp, &trunkCnt, trunkGrpCnt, trunkGrpNode);
			}
			_set_trunk_count(switchp, trunkCnt, trunkGrpCnt);
		}
	}

	// List is sorted, index set post list create.
	// Setup tier index for each switch
	for (t=0; t<sm_rt_dscvy_config.Fattree.tierCount; t++) {
		i = 0;
		for_all_tier_switches(topop, switchp, t) {
			switchp->tierIndex = i++;
			
			// IB_LOG_INFINI_INFO_FMT(__func__, "Switch %s tier %d, tierIndex %d",
						// sm_nodeDescString(switchp), switchp->tier, switchp->tierIndex);

			// Debug dump of fat tree info
			if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_LOW) {
				for_all_physical_ports(switchp, swportp) {
					if (!sm_valid_port(swportp) || swportp->state <= IB_PORT_DOWN)
						continue;
					IB_LOG_INFINI_INFO_FMT(__func__, "Switch %s "FMT_STL_PORT": type %s tier %d, tierIndex %d, trunk %d",
						sm_nodeDescString(switchp), STL_PORT_PRINTARGS(swportp),
						swportp->portData->uplink ? "uplink" : (swportp->portData->downlink ? "downlink" : "unknown"),
						switchp->tier, switchp->tierIndex, switchp->uplinkTrunkCnt);
				}
			}
		}
	}

    if (sm_config.adaptiveRouting.enable && sm_config.adaptiveRouting.fineGrained) {
        if (topop->num_nodes < SDR_8_ENTRY_THRESHOLD) {
            topop->sdc = NUM_SDR_ENTRIES_8;
        } else if (topop->num_nodes < SDR_4_ENTRY_THRESHOLD) {
            topop->sdc = NUM_SDR_ENTRIES_4;
        } else if (topop->num_nodes < SDR_2_ENTRY_THRESHOLD) {
            topop->sdc = NUM_SDR_ENTRIES_2;
        } else {
            topop->sdc = NUM_SDR_ENTRIES_1;
        }    
    }

	if (processedSwitches.nset_m == 0) {
		IB_LOG_WARN0("Disabling fattree due to topology error, setting to shortestpath");
		sm_shortestpath_make_routing_module(topop->routingModule);
	}

	if (processedSwitches.nset_m != new_switchesInUse.nset_m) {
		// Bad config or edge switch with no HFIs online.
		if (sm_rt_dscvy_config.Fattree.fis_on_same_tier) {
			if (sm_rt_dscvy_config.debug)
				IB_LOG_WARN_FMT(__func__, "Switch(es) unassigned to/out-of-bound (fattree) tier. All HFIs offline on edge switch or check TierCount in config file.");
		} else {
			IB_LOG_WARN_FMT(__func__, "Switch(es) unassigned to/out-of-bound (fattree) tier. Check fattree configuration.");
		}
	}

	bitset_free(&processedSwitches);

	return VSTATUS_OK;
}

Status_t
sm_routing_func_fattree_init_switches_personalities(Topology_t * topop)
{
	int t, topTier = 0;
	Port_t	*swportp, *nextPortp;
	Node_t	*switchp, *nextNodep;
	Status_t status = VSTATUS_OK;

	/* 
	 * Set Chip Personality for all switches 
	 */
	for (t=sm_rt_dscvy_config.Fattree.tierCount-1; t>=0; t--) {
		// Process fattree info of all switches
		for_all_tier_switches(topop, switchp, t) {
			topTier = MAX(topTier, switchp->tier);

			if (switchp->tier == topTier) {
				if (switchp->tier == 1) {
					topop->hlidInfo.edgeSwitches++;
					sm_set_sw_chip_personality(switchp, CP_TIER_TREE_EDGE_SWITCH);
				} else {
					topop->hlidInfo.coreSwitches++;
					sm_set_sw_chip_personality(switchp, CP_TIER_TREE_CORE_SWITCH);
				}
			} else {
				switch (switchp->tier) {
				case FT_1TIER_TREE:
					topop->hlidInfo.edgeSwitches++;
					sm_set_sw_chip_personality(switchp, CP_TIER_TREE_EDGE_SWITCH);
					break;
				case FT_2TIER_TREE:
					topop->hlidInfo.aggSwitches++;
					sm_set_sw_chip_personality(switchp, CP_TIER_TREE_AGG_SWITCH);	
					break;
				case FT_3TIER_TREE:
					topop->hlidInfo.coreSwitches++;
					sm_set_sw_chip_personality(switchp, CP_TIER_TREE_CORE_SWITCH);	
					break;
				default:
					// Maximm tier currently supported for Chip & Port Personality
					// feature is 3-tier
					sm_set_sw_chip_personality(switchp, CP_MAX);
					IB_LOG_WARN_FMT(__func__, "Unable to determine Chip Personality for switch %s: Unsupported fattree tier %d",
						sm_nodeDescString(switchp), switchp->tier);
					break;
				}
			}
		}
	}

	/* 
	 * Set Port Personality for all switch ports 
	 */
	for (t=sm_rt_dscvy_config.Fattree.tierCount-1; t>=0; t--) {
		// Process fattree info of all tier switches
		for_all_tier_switches(topop, switchp, t) {
			// Process fattree info of the switch ports
			for_all_physical_ports(switchp, swportp) {
				if (!sm_valid_port(swportp) || swportp->state <= IB_PORT_DOWN)
					continue;

				sm_set_sw_port_personality(swportp, PP_NONE);

				// Check neighbor node
				nextNodep = sm_find_node(topop, swportp->nodeno);
				if (!nextNodep) continue;

				nextPortp = sm_get_port(nextNodep, swportp->portno);
				if (!sm_valid_port(nextPortp) || nextPortp->state <= IB_PORT_DOWN)
					continue;

				if (sm_config.lid_strategy == LID_STRATEGY_HIERARCHICAL &&
					sm_HftGuidSwitchMap != NULL) {
					cl_map_item_t *cl_map_item =
						cl_qmap_get(sm_HftGuidSwitchMap, switchp->nodeInfo.NodeGUID);

					if (cl_map_item != cl_qmap_end(sm_HftGuidSwitchMap)) {
						// If a fault occurred, then the previous routes used to initially discovery
						// the switch might have been impacted; thereby, changing the discovery sequence
						// of when the SM discovers the switch.
						//
						// Check the HFT GUID Switch Map, as an initial sanity check of the
						// Chip Personality and tier.
						(void)check_group_hft_guid_switch_map(switchp, NULL, NULL, NULL, 1, cl_map_item);
					}
				}

				switch (switchp->personality) {
				case CP_TIER_TREE_EDGE_SWITCH:
					// In at least 1-tier fattree (or higher x-tier fattree)
					if (nextNodep->nodeInfo.NodeType == NI_TYPE_CA) {
						// Only assign personality to the switch port. HFIs do not
						// have chip and port personalities.
						sm_set_sw_port_personality(swportp, PP_TIER_TREE_HFI_PORT);
						switchp->processorDownLinks = 1;
						bitset_set(&switchp->downLinks, swportp->index);
						// Add port to down links port group.
						switchp->downLinksPortGroup[switchp->downLinksPortGroupCount++] = swportp->index;
					} else {
						switch (nextNodep->personality) {
						case CP_TIER_TREE_EDGE_SWITCH:
							// In 1-tier fattree
							sm_set_sw_port_personality(swportp, PP_TIER_TREE_EDGE_PORT);	// 1-tier fattree
							break;
						case CP_TIER_TREE_AGG_SWITCH:
							// In at least 3-tier fattree (or higher x-tier fattree)
							sm_set_sw_port_personality(swportp, PP_TIER_TREE_EDGE_AGG_PORT);
							bitset_set(&switchp->upLinks, swportp->index);
							// Add port to up links port group.
							switchp->upLinksPortGroup[switchp->upLinksPortGroupCount++] = swportp->index;
							break;
						case CP_TIER_TREE_CORE_SWITCH:
							// In at least 2-tier fattree (or higher x-tier fattree)
							sm_set_sw_port_personality(swportp, PP_TIER_TREE_CORE_PORT);
							bitset_set(&switchp->upLinks, swportp->index);
							// Add port to up links port group.
							switchp->upLinksPortGroup[switchp->upLinksPortGroupCount++] = swportp->index;
							break;
						default:
							// Unexpected chip personality
							sm_set_sw_port_personality(swportp, PP_MAX);
							IB_LOG_WARN_FMT(__func__, "Unexpected Fattree chip personality for Edge neighbor switch %s: %d, %s",
								sm_nodeDescString(nextNodep), nextNodep->personality, StlChipPersonalityToText(nextNodep->personality));
							break;
						}
					}
					break;

				case CP_TIER_TREE_AGG_SWITCH:
					// In at least 3-tier fattree (or higher x-tier fattree)
					switch (nextNodep->personality) {
					case CP_TIER_TREE_EDGE_SWITCH:
						sm_set_sw_port_personality(swportp, PP_TIER_TREE_EDGE_PORT);
						bitset_set(&switchp->downLinks, swportp->index);
						// Add port to down links port group.
						switchp->downLinksPortGroup[switchp->downLinksPortGroupCount++] = swportp->index;
						break;
					case CP_TIER_TREE_CORE_SWITCH:
						sm_set_sw_port_personality(swportp, PP_TIER_TREE_CORE_PORT);
						bitset_set(&switchp->upLinks, swportp->index);
						// Add port to up links port group.
						switchp->upLinksPortGroup[switchp->upLinksPortGroupCount++] = swportp->index;
						break;
					default:
						// Unexpected chip personality
						sm_set_sw_port_personality(swportp, PP_MAX);
						IB_LOG_WARN_FMT(__func__, "Unexpected Fattree chip personality for Aggregate neighbor switch %s: %d, %s",
							sm_nodeDescString(nextNodep), nextNodep->personality, StlChipPersonalityToText(nextNodep->personality));
						break;
					}
					break;

				case CP_TIER_TREE_CORE_SWITCH:
					// In at least 2-tier fattree (or higher x-tier fattree)
					switch (nextNodep->personality) {
					case CP_TIER_TREE_AGG_SWITCH:
						sm_set_sw_port_personality(swportp, PP_TIER_TREE_CORE_AGG_PORT);
						bitset_set(&switchp->downLinks, swportp->index);
						// Add port to down links port group.
						switchp->downLinksPortGroup[switchp->downLinksPortGroupCount++] = swportp->index;
						break;
					case CP_TIER_TREE_EDGE_SWITCH:
						sm_set_sw_port_personality(swportp, PP_TIER_TREE_EDGE_PORT);
						bitset_set(&switchp->downLinks, swportp->index);
						// Add port to down links port group.
						switchp->downLinksPortGroup[switchp->downLinksPortGroupCount++] = swportp->index;
						break;
					default:
						// Unexpected chip personality
						sm_set_sw_port_personality(swportp, PP_MAX);
						IB_LOG_WARN_FMT(__func__, "Unexpected Fattree chip personality for Core neighbor switch %s: %d, %s",
							sm_nodeDescString(nextNodep), nextNodep->personality, StlChipPersonalityToText(nextNodep->personality));
						break;
					}
					break;

				default:
					// Unknown chip personality
					sm_set_sw_port_personality(swportp, PP_MAX);
					IB_LOG_WARN_FMT(__func__, "Invalid Fattree chip personality for switch %s: %d, %s",
						sm_nodeDescString(switchp), switchp->personality, StlChipPersonalityToText(switchp->personality));
					break;
				}

				if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_LOW) {
					IB_LOG_INFINI_INFO_FMT(__func__, "Switch %s "FMT_STL_PORT": type %s tier %d, tierIndex %d, trunk %d CP: %d, %s PP: %d, %s",
						sm_nodeDescString(switchp), STL_PORT_PRINTARGS(swportp),
						swportp->portData->uplink ? "uplink" : (swportp->portData->downlink ? "downlink" : "unknown"),
						switchp->tier, switchp->tierIndex, switchp->uplinkTrunkCnt,
						switchp->personality, StlChipPersonalityToText(switchp->personality),
						swportp->portData->personality, StlPortPersonalityToText(swportp->portData->personality));
				}
			}
		}
	}

	if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_MEDIUM) {
		(void)dump_fattree_switches_personalities(topop);
	}

	if (sm_config.lid_strategy == LID_STRATEGY_HIERARCHICAL) {
		// Determine the routnig method to be used to generate HLID
		topop->hlidRouteMethod = sm_get_hlid_route_method(topop);
		if (topop->hlidRouteMethod == HLID_ROUTE_BY_GROUP) {
			status = sm_fattree_hlid_init_switches_groups(topop);
		}
	}

	return status;
}


RoutingFuncs_t defaultRoutingFuncs = {
    pre_process_discovery:		sm_routing_func_pre_process_discovery_noop,
    discover_node:				sm_routing_func_discover_node_noop,
    discover_node_port:			sm_routing_func_discover_node_port_noop,
    post_process_discovery:		sm_routing_func_post_process_discovery_noop,
    post_process_routing:		sm_routing_func_post_process_routing_noop,
    post_process_routing_copy:	sm_routing_func_post_process_routing_copy_noop,
    allocate_cost_matrix:		sm_routing_func_alloc_cost_matrix_floyds,
    initialize_cost_matrix:		sm_routing_func_init_cost_matrix_floyds,
    calculate_cost_matrix:		sm_routing_func_calc_cost_matrix_floyds,
    routing_mode:				sm_routing_func_routing_mode_linear,
    get_hierarchical_lid:		sm_routing_func_get_reserved_lid,
    get_hierarchical_selects:	sm_routing_func_get_hier_selects_none,
    override_in_use:			sm_routing_func_false,
    requires_dr:				sm_routing_func_node_false,
    extended_scsc_in_use:		sm_routing_func_false,
    copy_routing:				sm_routing_func_copy_routing_lfts,
    init_switch_routing:		sm_routing_func_init_switch_routing_lfts,
	setup_switches_lrdr:		sm_setup_switches_lrdr_wave_discovery_order,
    calculate_routes: 			sm_routing_func_calculate_lft,
    setup_xft:					sm_routing_func_setup_xft,
    select_ports:				sm_routing_func_select_ports,
    setup_pgs:					sm_routing_func_setup_pgs,
    get_port_group:				sm_routing_func_get_port_group,
    select_slsc_map:			sm_routing_func_select_slsc_map,
    select_scsl_map:			sm_routing_func_select_scsl_map,
    select_scsc_map:			sm_routing_func_select_scsc_map,
    select_scvl_map:			sm_routing_func_select_scvl_map_fixedmap,
    select_vlvf_map:			sm_routing_func_select_vlvf_map,
    select_vlbw_map:			sm_routing_func_select_vlbw_map,
    select_scvlr_map:			sm_routing_func_select_scvlr_map,
    select_sitscvlt_map:		sm_routing_func_select_sitscvlt_map_fixedmap,
    fill_stl_vlarb_table:		sm_routing_func_fill_stl_vlarb_table,
    select_path_lids:			sm_routing_func_select_path_lids,
    process_swIdx_change:		sm_routing_func_process_swIdx_change_noop,
    fill_stl_downstream_portmap:sm_routing_func_fill_stl_downstream_portmap,
	fill_stl_switch_telemetry_exchange: sm_routing_func_fill_stl_switch_telemetry_exchange,
	fill_stl_switch_congestion_exchange: sm_routing_func_fill_stl_switch_congestion_exchange,
    check_switch_path_change:	sm_routing_func_check_switch_path_change,
    needs_routing_recalc: 		sm_routing_func_needs_lft_recalc,
    can_send_partial_routes:	sm_routing_func_false,
	do_spine_check:				sm_routing_func_do_spine_check,
    write_minimal_routes:		sm_routing_func_write_minimal_lft_blocks,
    write_full_routes_LR:		sm_routing_func_write_full_lfts_LR,
    route_old_switch:			sm_routing_func_route_old_switch,
	build_spanning_trees:		sm_build_spanning_trees,
    handle_fabric_change:		sm_routing_func_handle_fabric_change,
	update_bw:					sm_routing_func_update_bw,
	assign_scs_to_sls:			sm_routing_func_assign_scs_to_sls_fixedmap,
	assign_sls:					sm_routing_func_assign_sls,
	mcast_isolation_required:	sm_routing_func_false,
	overlay_mcast:				sm_routing_func_false,
	min_vls:					sm_routing_func_min_vls,
	max_vls:					sm_routing_func_max_vls,
	num_routing_scs:			sm_routing_func_one_routing_scs,
    oversubscribe_factor:		sm_routing_func_no_oversubscribe,
	delete_node:				sm_routing_func_delete_node,
	process_xml_config:			sm_routing_func_process_xml_config_noop
};
