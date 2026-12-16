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

#include "sm_l.h"

extern uint64_t hftControlTime;
extern uint64_t hftMinimalWriteTime;
extern uint64_t hftWriteTime;
extern uint64_t hftOverrideWriteTime;

Status_t
sm_check_hft_send(Topology_t * topop, Node_t *switchp)
{
	Status_t status = VSTATUS_OK;
	uint16_t totalBlocks = 1;
	uint16_t numBlocks = 1;
	uint16_t b = 0;
	uint32_t amod=0;
	SmpAddr_t addr;
	STL_HFT_DATA *hft;
	Port_t* swportp;
	int hftSent = 0;
	
	swportp = sm_get_port(switchp, 0); 
	if (!sm_valid_port(swportp)) {
		IB_LOG_ERROR_FMT(__func__, "Failed to setup Hierarchical Forwarding "
					 	"Table on switch %s, node guid "
					 	FMT_U64 ", index %d, with rc 0x%.8X",
					 	sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID, switchp->index, status);
		return VSTATUS_BAD;
	}

	smp_addr_set_stl_lr(topop, sm_lid, swportp->portData->lid, swportp, &addr);

	if (bitset_nset(&switchp->dirty.HftFdb)) {
		// write the changed routing tables
		for (hft = switchp->hft[STL_HFT_ROUTE_DATA]; hft; hft=hft->next) {
			// write the routes if recorded as dirty
			if (!bitset_test(&switchp->dirty.HftFdb, hft->TableNum)) continue;

			totalBlocks = STL_HFT_BLOCKS(hft->TableSize, OPORTS_PER_BLOCK);
			for (b = 0; b < totalBlocks; b+= STL_NUM_HFT_BLOCKS_PER_DRSMP) {
				numBlocks = MIN(STL_NUM_HFT_BLOCKS_PER_LRSMP, totalBlocks-b);

				amod = (numBlocks << 24) | (hft->TableNum << 20) | b;
				smp_addr_set_stl_lr(topop, sm_lid, swportp->portData->lid, swportp, &addr);

				status = SM_Set_HFT_Dispatch(fd_topology, amod, &addr,
										&hft->Hft.Routes[b], hft->Ports, hft->Ports,
										sm_config.mkey, switchp, &sm_asyncDispatch);
				if (status != VSTATUS_OK) {
					IB_LOG_ERROR_FMT(__func__, "Failed to setup Hierarchical Forwarding "
							 	"Table %d on switch %s, node guid "
							 	FMT_U64 ", index %d, with rc 0x%.8X", hft->TableNum,
							 	sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID, switchp->index, status);
					break;
				}
				hftSent = 1;
			}
			if (status != VSTATUS_OK)
				break;
		}

	}

	if (status == VSTATUS_OK &&
		switchp->dirty.HftControl &&
		switchp->hft[STL_HFT_CONTROL_DATA]) {
		// DLIDTop resides in control, check for update
		status = SM_Set_HFT_Control_Dispatch(fd_topology, 0, &addr,
						switchp->hft[STL_HFT_CONTROL_DATA]->Hft.Control, sm_config.mkey, switchp, &sm_asyncDispatch);
		if (status != VSTATUS_OK) {
			IB_LOG_ERROR_FMT(__func__, "Failed to setup Hierarchical Control "
						"on switch %s, node guid " FMT_U64 ", index %d, with rc 0x%.8X",
						sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID, switchp->index, status);
		} else {
			hftSent = 1;
		}
	}

	if (status == VSTATUS_OK &&
		bitset_nset(&switchp->dirty.HftTableControl)) {
		// Tops reside in table control, check for update

		for (hft = switchp->hft[STL_HFT_TABLE_CONTROL_DATA]; hft; hft=hft->next) {
			// write the table control data if recorded as dirty
			if (!bitset_test(&switchp->dirty.HftTableControl, hft->TableNum)) continue;

			amod = hft->TableNum << 20;
			status = SM_Set_HFT_TableControl_Dispatch(fd_topology, amod, &addr,
						hft->Hft.TableControl, hft->Ports, hft->Ports, sm_config.mkey, switchp, &sm_asyncDispatch);
			if (status != VSTATUS_OK) {
				IB_LOG_ERROR_FMT(__func__, "Failed to setup Hierarchical Table Control (%d) "
					 		"on switch %s, node guid " FMT_U64 ", index %d, with rc 0x%.8X", hft->TableNum,
					 		sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID, switchp->index, status);
				break;
			}
			hftSent = 1;
		}
	}

	if (hftSent) {
		if (status != VSTATUS_OK) {
			sm_dispatch_clear(&sm_asyncDispatch);
		} else {
			status = sm_dispatch_wait(&sm_asyncDispatch);
			if (status != VSTATUS_OK) {
				sm_dispatch_clear(&sm_asyncDispatch);
				IB_LOG_INFINI_INFORC
					("sm_send_hfts: failed to service the dispatch queue for full HFT programming rc:", status);

			} else {
				bitset_clear_all(&switchp->dirty.HftFdb);
				bitset_clear_all(&switchp->dirty.HftTableControl);
				switchp->dirty.HftControl = 0;
			}
		}
	}

	if (status == VSTATUS_OK &&
		switchp->dirty.HftOverrides) {
		status = sm_send_hft_overrides(topop, switchp);
	}

	return status;
}

Status_t
sm_send_hfts(Topology_t * topop, Node_t *switchp)
{
	Status_t status = VSTATUS_OK;
	uint16_t totalBlocks = 1;
	uint16_t numBlocks = 1;
	uint16_t b = 0;
	uint32_t amod=0;
	SmpAddr_t addr = SMP_ADDR_CREATE_DR(switchp->path);
	STL_HFT_DATA *hft;
	Port_t* swportp;
	uint64_t sTime, eTime;

	if (sm_config.sm_debug_perf)
		vs_time_get(&sTime);

	if (sm_config.sm_debug_routing)
		IB_LOG_INFINI_INFO_FMT(__func__, "Sending all HFTs for switch %s: "FMT_U64,
						sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID);

    swportp = sm_get_port(switchp, 0); 
    if (!sm_valid_port(swportp)) {
		IB_LOG_ERROR_FMT(__func__, "Failed to setup Hierarchical Forwarding "
					 	"Table on switch %s, node guid "
					 	FMT_U64 ", index %d, with rc 0x%.8X",
					 	sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID, switchp->index, status);
        return VSTATUS_BAD;
    }

	if (!topop->routingModule->funcs.requires_dr(topop, switchp))
		smp_addr_set_stl_lr(topop, sm_lid, swportp->portData->lid, swportp, &addr);

	// write the routes
	for (hft = switchp->hft[STL_HFT_ROUTE_DATA]; hft; hft=hft->next) {
		totalBlocks = STL_HFT_BLOCKS(hft->TableSize, OPORTS_PER_BLOCK);

		for (b = 0; b < totalBlocks; b+= STL_NUM_HFT_BLOCKS_PER_DRSMP) {
			numBlocks = MIN(STL_NUM_HFT_BLOCKS_PER_DRSMP, totalBlocks-b);

			amod = (numBlocks << 24) | (hft->TableNum << 20) | b;

			status = SM_Set_HFT_Dispatch(fd_topology, amod, &addr,
										&hft->Hft.Routes[b], hft->Ports, hft->Ports,
										sm_config.mkey, switchp, &sm_asyncDispatch);
			if (status != VSTATUS_OK) {
				IB_LOG_ERROR_FMT(__func__, "Failed to setup Hierarchical Forwarding "
							 	"Table %d on switch %s, node guid "
							 	FMT_U64 ", index %d, with rc 0x%.8X", hft->TableNum,
							 	sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID, switchp->index, status);
				break;
			}
		}
		if (status != VSTATUS_OK)
			break;
	}

	if (status != VSTATUS_OK) {
		sm_dispatch_clear(&sm_asyncDispatch);
	} else {
		status = sm_dispatch_wait(&sm_asyncDispatch);
		if (status != VSTATUS_OK) {
			sm_dispatch_clear(&sm_asyncDispatch);
			IB_LOG_INFINI_INFORC
				("sm_send_hfts: failed to service the dispatch queue for full HFT programming rc:", status);
		}
	}

	if (sm_config.sm_debug_perf) {
		vs_time_get(&eTime);
		hftWriteTime += eTime-sTime;
		vs_time_get(&sTime);
	}

	if (status == VSTATUS_OK &&
		switchp->dirty.HftOverrides) {
		status = sm_send_hft_overrides(topop, switchp);
	}

	if (sm_config.sm_debug_perf) {
		vs_time_get(&eTime);
		hftOverrideWriteTime += eTime-sTime;
	}

	return status;
}

Status_t
sm_copy_hfts(Topology_t * topop, Node_t * switchp, const Node_t * oldswitchp)
{
	Status_t status = VSTATUS_OK;
	int	section, dataSize;
	STL_HFT_DATA *oldhft, *hft, *lasthft;

	if (sm_config.sm_debug_routing)
		IB_LOG_INFINI_INFO_FMT(__func__, "Copying HFTs for switch %s: "FMT_U64,
							sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID);

	for (section=0; section<STL_HFT_MAX_DATA_TYPES; section++) {
		if (switchp->hft[section]) {
			IB_LOG_ERROR_FMT(__func__, "routing table %d already set up for: %s",
				section, sm_nodeDescString(switchp));
			continue;
		}

		lasthft = NULL;
		for (oldhft = oldswitchp->hft[section]; oldhft; oldhft=oldhft->next) {
			status =  vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *) &hft);
			if (status != VSTATUS_OK)
				return VSTATUS_BAD;

			memcpy((void *) hft, oldhft, sizeof(STL_HFT_DATA));
			hft->next = NULL;
			hft->Hft.HftPtr = NULL;

			if (!lasthft) {
				switchp->hft[section] = hft;
			} else {
				lasthft->next = hft;
			}
			lasthft = hft;

			switch(section) {
				case STL_HFT_CONTROL_DATA: {
					dataSize = sizeof(STL_HIERARCHICAL_CONTROL);
				} break;
				case STL_HFT_SELECT_DATA: {
					dataSize = hft->TableSize * sizeof(STL_HFT_SELECT);
				} break;
				case STL_HFT_TABLE_CONTROL_DATA: {
					dataSize = sizeof(STL_HFT_TBL_CONTROL);
				} break;
				case STL_HFT_ROUTE_DATA: {
					dataSize = STL_HFT_BLOCKS(hft->TableSize, OPORTS_PER_BLOCK) * sizeof(STL_HFT_BLK);
				} break;
				case STL_HFT_OVERRIDE_DATA: {
					dataSize = sizeof(STL_HFT_OVERRIDE)*switchp->switchInfo.HierarchicalOverrideCap;
				} break;
				case STL_HFT_BCAM_OVERRIDE_DATA: {
					dataSize = sizeof(STL_HFT_BCAM_OVERRIDE)*switchp->switchInfo.HierarchicalOverrideCap;
				} break;
				default:
					continue;
 			}

			status = vs_pool_alloc(&sm_pool, dataSize, &hft->Hft.HftPtr);
			if (status != VSTATUS_OK) return status;
			memcpy(hft->Hft.HftPtr, oldhft->Hft.HftPtr, dataSize);
		}
	}
	return VSTATUS_OK;
}

Status_t
sm_recover_HFT_override(Topology_t * topop, Node_t *switchp, int useLR)
{
	Status_t 		status=VSTATUS_OK;
	int 			port, maxEntries, maxEntriesPerSMP;
	STL_HFT_DATA	*hft;
	STL_PORTMASK 	donePortMask[4] = {0};
	SmpAddr_t		addr = SMP_ADDR_CREATE_DR(switchp->path);
	uint16_t		entry, numEntries, nextEntry=0;
	Port_t			*swportp;
	STL_HFT_OVERRIDE *recoverEntries;
	
	if (sm_config.sm_debug_routing)
		IB_LOG_INFINI_INFO_FMT(__func__, "Reading overrides for switch %s: "FMT_U64,
							sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID);

	swportp = sm_get_port(switchp, 0); 
	if (!sm_valid_port(swportp)) {
		IB_LOG_ERROR_FMT(__func__, "Failed to setup Hierarchical Forwarding "
					 	"Table on switch %s, node guid "
					 	FMT_U64 ", index %d, with rc 0x%.8X",
					 	sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID, switchp->index, status);
		return VSTATUS_BAD;
	}

	// Free old TCAM data
	while (switchp->hft[STL_HFT_OVERRIDE_DATA]) {
		hft = switchp->hft[STL_HFT_OVERRIDE_DATA];
		switchp->hft[STL_HFT_OVERRIDE_DATA] = switchp->hft[STL_HFT_OVERRIDE_DATA]->next;
		vs_pool_free(&sm_pool, hft->Hft.HftPtr);
		vs_pool_free(&sm_pool, hft);
	}

	if (useLR){
		maxEntriesPerSMP = STL_NUM_HFT_OVERRIDES_PER_LRSMP;
		smp_addr_set_stl_lr(topop, sm_lid, swportp->portData->lid, swportp, &addr);
	} else {
		maxEntriesPerSMP = STL_NUM_HFT_OVERRIDES_PER_DRSMP;
	}

	port = 1;
	maxEntries = switchp->switchInfo.HierarchicalOverrideCap;
	memset(donePortMask, 0, STL_PORT_SELECTMASK_SIZE);

	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_OVERRIDE) * maxEntriesPerSMP, (void*) &recoverEntries);
	if (status != VSTATUS_OK) goto done;

	while (port <= switchp->nodeInfo.NumPorts) {
		status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *)&hft);
		if (status != VSTATUS_OK) goto done;

   		memset(hft, 0, sizeof(STL_HFT_DATA));
   		hft->next = switchp->hft[STL_HFT_OVERRIDE_DATA];
   		switchp->hft[STL_HFT_OVERRIDE_DATA] = hft;
   		hft->TableType = STL_HFT_OVERRIDE_DATA;
   		hft->TableSize = switchp->switchInfo.HierarchicalOverrideCap;

		StlAddPortToPortMask(hft->Ports, port);
		StlCombinePortMasks(donePortMask, hft->Ports);

		status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_OVERRIDE) * maxEntries, &hft->Hft.HftPtr);
		if (status != VSTATUS_OK) goto done;

   		memset(hft->Hft.HftPtr, 0, sizeof(STL_HFT_OVERRIDE)*maxEntries);

		for (entry=0; entry<maxEntries; entry=nextEntry) {
			int i;
			numEntries = MIN(maxEntriesPerSMP, maxEntries-entry);

			status = SM_Get_HFT_Override(fd_topology, (numEntries << 24) | entry,
									&addr, recoverEntries, hft->Ports);
			if (status != VSTATUS_OK) {
				IB_LOG_ERROR_FMT(__func__, "Failed to recover hierarchical Override for %s (0x%"PRIx64")",
								switchp->nodeDesc.NodeString, switchp->nodeInfo.NodeGUID);
				goto done;
			}

			// copy over valid entries to proper index
			for (i=0; i<numEntries; i++) {
				if (!recoverEntries[i].s.Valid) break;
				hft->Hft.Overrides[recoverEntries[i].Index] = recoverEntries[i];
			}

			// only returns valid entries
			if (!recoverEntries[numEntries-1].s.Valid)
				break;

			nextEntry = recoverEntries[numEntries-1].Index + 1;
		}

		// Should return all ports the data applies to, add to completed port list and get next. 
		StlCombinePortMasks(donePortMask, hft->Ports);
		port = StlGetNextUnusedPortInPortMask(donePortMask, port);
	}

done:
	vs_pool_free(&sm_pool, recoverEntries);
	
	return status;
}

Status_t
sm_recover_HFT_BCAM_override(Topology_t * topop, Node_t *switchp, int useLR)
{
	Status_t 		status=VSTATUS_OK;
	int 			port, maxEntries, maxEntriesPerSMP;
	STL_HFT_DATA	*hft;
	STL_PORTMASK 	donePortMask[4] = {0};
	SmpAddr_t		addr = SMP_ADDR_CREATE_DR(switchp->path);
	uint16_t		entry, numEntries, nextEntry=0;
	Port_t			*swportp;
	STL_HFT_BCAM_OVERRIDE *recoverEntries;
	
	if (sm_config.sm_debug_routing)
		IB_LOG_INFINI_INFO_FMT(__func__, "Reading BCAM overrides for switch %s: "FMT_U64,
							sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID);

	swportp = sm_get_port(switchp, 0); 
	if (!sm_valid_port(swportp)) {
		IB_LOG_ERROR_FMT(__func__, "Failed to setup Hierarchical Forwarding "
					 	"Table on switch %s, node guid "
					 	FMT_U64 ", index %d, with rc 0x%.8X",
					 	sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID, switchp->index, status);
		return VSTATUS_BAD;
	}

	// Free old data
	while (switchp->hft[STL_HFT_BCAM_OVERRIDE_DATA]) {
		hft = switchp->hft[STL_HFT_BCAM_OVERRIDE_DATA];
		switchp->hft[STL_HFT_BCAM_OVERRIDE_DATA] = switchp->hft[STL_HFT_BCAM_OVERRIDE_DATA]->next;
		vs_pool_free(&sm_pool, hft->Hft.HftPtr);
		vs_pool_free(&sm_pool, hft);
	}

	if (useLR){
		maxEntriesPerSMP = STL_NUM_HFT_BCAM_OVERRIDES_PER_LRSMP;
		smp_addr_set_stl_lr(topop, sm_lid, swportp->portData->lid, swportp, &addr);
	} else {
		maxEntriesPerSMP = STL_NUM_HFT_BCAM_OVERRIDES_PER_DRSMP;
	}

	port = 1;
	maxEntries = switchp->switchInfo.HierarchicalOverrideCap;
	memset(donePortMask, 0, STL_PORT_SELECTMASK_SIZE);

	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_BCAM_OVERRIDE) * maxEntriesPerSMP, (void*) &recoverEntries);
	if (status != VSTATUS_OK) goto done;

	while (port <= switchp->nodeInfo.NumPorts) {
		status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *)&hft);
		if (status != VSTATUS_OK) goto done;

   		memset(hft, 0, sizeof(STL_HFT_DATA));
   		hft->next = switchp->hft[STL_HFT_BCAM_OVERRIDE_DATA];
   		switchp->hft[STL_HFT_BCAM_OVERRIDE_DATA] = hft;
   		hft->TableType = STL_HFT_BCAM_OVERRIDE_DATA;
   		hft->TableSize = switchp->switchInfo.HierarchicalOverrideCap;

		StlAddPortToPortMask(hft->Ports, port);
		StlCombinePortMasks(donePortMask, hft->Ports);

		status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_BCAM_OVERRIDE) * maxEntries, &hft->Hft.HftPtr);
		if (status != VSTATUS_OK) goto done;

   		memset(hft->Hft.HftPtr, 0, sizeof(STL_HFT_BCAM_OVERRIDE)*maxEntries);

		for (entry=0; entry<maxEntries; entry=nextEntry) {
			int i;
			STL_MATCH_DATA mask;

			numEntries = MIN(maxEntriesPerSMP, maxEntries-entry);
			memset(&mask, 0, sizeof(STL_MATCH_DATA));

			status = SM_Get_HFT_BCAM_Override(fd_topology, (numEntries << 24) | entry,
									&addr, &mask, recoverEntries, hft->Ports);
			if (status != VSTATUS_OK) {
				IB_LOG_ERROR_FMT(__func__, "Failed to recover hierarchical BCAM Override for %s (0x%"PRIx64")",
								switchp->nodeDesc.NodeString, switchp->nodeInfo.NodeGUID);
				goto done;
			}

			// copy over the mask
			memcpy(&hft->BcamOverridesMask, &mask, sizeof(STL_MATCH_DATA));
			// copy over valid entries to proper index
			for (i=0; i<numEntries; i++) {
				if (!recoverEntries[i].s.Valid) break;
				hft->Hft.BcamOverrides[recoverEntries[i].Index] = recoverEntries[i];
			}

			// only returns valid entries
			if (!recoverEntries[numEntries-1].s.Valid)
				break;

			nextEntry = recoverEntries[numEntries-1].Index + 1;
		}

		// Should return all ports the data applies to, add to completed port list and get next. 
		StlCombinePortMasks(donePortMask, hft->Ports);
		port = StlGetNextUnusedPortInPortMask(donePortMask, port);
	}

done:
	vs_pool_free(&sm_pool, recoverEntries);
	
	return status;
}

Status_t
sm_recover_hierarchical_override(Topology_t * topop)
{
	Node_t *		switchp;
	uint64_t        sTime, eTime;

	vs_time_get(&sTime);

	for_all_switch_nodes(topop, switchp) {
		if (bitset_test(&old_switchesInUse, switchp->index))
			continue;

		if (switchp->switchInfo.CapabilityMask.s.IsBcamOverrideSupported) {
			if (switchp->hft[STL_HFT_BCAM_OVERRIDE_DATA]) {
				IB_LOG_WARN_FMT(__func__, "Hierarchical BCAM Override already exists for %s (0x%"PRIx64")",
						switchp->nodeDesc.NodeString, switchp->nodeInfo.NodeGUID);
				continue;
			}
			sm_recover_HFT_BCAM_override(topop, switchp, 0);
		} else {
			if (switchp->hft[STL_HFT_OVERRIDE_DATA]) {
				IB_LOG_WARN_FMT(__func__, "Hierarchical Override already exists for %s (0x%"PRIx64")",
						switchp->nodeDesc.NodeString, switchp->nodeInfo.NodeGUID);
				continue;
			}
			sm_recover_HFT_override(topop, switchp, 0);
		}
	}

	vs_time_get(&eTime);
	IB_LOG_INFINI_INFO("END Recover HFT Overrides; elapsed time(usecs)=", (int)(eTime-sTime));

	return VSTATUS_OK;
}

Status_t
sm_send_hft_overrides(Topology_t *topop, Node_t *switchp)
{
	Status_t		status = VSTATUS_OK;
	uint16_t		entry = 0;
	uint32_t		amod=0;
	SmpAddr_t		addr = SMP_ADDR_CREATE_DR(switchp->path);
	STL_HFT_DATA	*hft;
	Port_t			*swportp;
	int 			lastTable = switchp->switchInfo.HierarchicalRouteTableCap - 1;
	int				start = 0;
	uint8_t 		bcamOverride = switchp->switchInfo.CapabilityMask.s.IsBcamOverrideSupported;

	if (!switchp->dirty.HftOverrides)
		return VSTATUS_OK;

	if (sm_config.sm_debug_routing)
		IB_LOG_INFINI_INFO_FMT(__func__, "Writing overrides for switch %s: "FMT_U64,
							sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID);

	swportp = sm_get_port(switchp, 0); 
	if (!sm_valid_port(swportp)) {
		IB_LOG_ERROR_FMT(__func__, "Failed to setup Hierarchical Forwarding "
					 	"Table on switch %s, node guid "
					 	FMT_U64 ", index %d, with rc 0x%.8X",
					 	sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID, switchp->index, status);
		return VSTATUS_BAD;
	}

	if (!topop->routingModule->funcs.requires_dr(topop, switchp))
		smp_addr_set_stl_lr(topop, sm_lid, swportp->portData->lid, swportp, &addr);

	for (hft = switchp->dirty.HftOverrides; hft; hft=switchp->dirty.HftOverrides) {
		start = 0;
		int numOverridesPerDrSmp = (bcamOverride) ? STL_NUM_HFT_BCAM_OVERRIDES_PER_DRSMP : STL_NUM_HFT_OVERRIDES_PER_DRSMP;

		if (topop->routingModule->funcs.override_in_use() &&
			(switchp->smlidHftTable == lastTable || switchp->localHftTable == lastTable)) {
			// first block already written during minimal writes
			start = MIN(numOverridesPerDrSmp, hft->TableSize);
		}

		for (entry=start; entry < hft->TableSize; entry+= numOverridesPerDrSmp) {
			amod = (MIN(numOverridesPerDrSmp, hft->TableSize-entry)) << 24;

			if (bcamOverride) {
				status = SM_Set_HFT_BCAM_Override_Dispatch(fd_topology, amod, &addr,
									&hft->BcamOverridesMask, &hft->Hft.BcamOverrides[entry], hft->Ports, hft->Ports,
									sm_config.mkey, switchp, &sm_asyncDispatch);
			} else {
				status = SM_Set_HFT_Override_Dispatch(fd_topology, amod, &addr,
									&hft->Hft.Overrides[entry], hft->Ports, hft->Ports,
									sm_config.mkey, switchp, &sm_asyncDispatch);
			}
			if (status != VSTATUS_OK) {
				IB_LOG_ERROR_FMT(__func__, "Failed to setup Hierarchical %s Overrides "
							 	"on switch %s, node guid "
							 	FMT_U64 ", index %d, with rc 0x%.8X",
								(bcamOverride) ? "BCAM" : "TCAM",
							 	sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID, switchp->index, status);
				break;
			}
			// TBD - update instead of re-read
		}
		if (status != VSTATUS_OK)
			break;

		// Free outstanding request list.
		switchp->dirty.HftOverrides = switchp->dirty.HftOverrides->next;
		vs_pool_free(&sm_pool, hft->Hft.HftPtr);
		vs_pool_free(&sm_pool, hft);
	}

	if (status != VSTATUS_OK) {
		sm_dispatch_clear(&sm_asyncDispatch);
	} else {
		status = sm_dispatch_wait(&sm_asyncDispatch);
		if (status != VSTATUS_OK) {
			sm_dispatch_clear(&sm_asyncDispatch);
			IB_LOG_INFINI_INFORC
				("sm_send_hfts: failed to service the dispatch queue for full HFT programming rc:", status);
		}
	}

	if (bcamOverride) {
		sm_recover_HFT_BCAM_override(topop, switchp, !topop->routingModule->funcs.requires_dr(topop, switchp));
	} else {
		sm_recover_HFT_override(topop, switchp, !topop->routingModule->funcs.requires_dr(topop, switchp));
	}

	return status;
}

Status_t
sm_routing_func_write_minimal_hft_blocks(Topology_t * topop, Node_t * switchp, SmpAddr_t * addr)
{
	/*
	 * Use DR to send just enough of the HFT to allow the target switch to 
	 * communicate with the SM.  Note that LRDR cannot be used, with multiple
	 * tables, we would have to have enough metadata to determine which of
	 * the tables are associated with VL15 routing.
	 */
	Status_t status = VSTATUS_OK;
	uint32_t amod;
	SmpAddr_t switchp_addr = SMP_ADDR_CREATE_DR(switchp->path);
	STL_HFT_DATA *hft;
	int i, b=0;
	uint16_t totalBlocks, numBlocks = 1;
	int lastTable = switchp->switchInfo.HierarchicalRouteTableCap - 1;
	uint64_t sTime, eTime;
	uint8_t bcamOverride = switchp->switchInfo.CapabilityMask.s.IsBcamOverrideSupported;

	if (sm_config.sm_debug_perf)
		vs_time_get(&sTime);

	// write the control tables
	// table control and select data only written once
	int tableStart = bitset_test(&old_switchesInUse, switchp->swIdx) ? STL_HFT_TABLE_CONTROL_DATA : STL_HFT_CONTROL_DATA;

	for (i= tableStart; i<= STL_HFT_TABLE_CONTROL_DATA; i++) {
		for (hft = switchp->hft[i]; hft; hft=hft->next) {
			if (i == STL_HFT_CONTROL_DATA) {
				amod = 0;
				status = SM_Set_HFT_Control_Dispatch(fd_topology, amod, &switchp_addr,
							hft->Hft.Control, sm_config.mkey, switchp, &sm_asyncDispatch);
				if (status != VSTATUS_OK) {
					IB_LOG_ERROR_FMT(__func__, "Failed to setup Hierarchical Control "
									"on switch %s, node guid " FMT_U64 ", index %d, with rc 0x%.8X",
									sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID, switchp->index, status);
					break;
				}

			} else if (i == STL_HFT_SELECT_DATA) {
				totalBlocks = hft->TableSize;

				for (b = 0; b < totalBlocks; b+= STL_NUM_HFT_SELECTS_PER_DRSMP) {
					numBlocks = MIN(STL_NUM_HFT_SELECTS_PER_DRSMP, totalBlocks-b);
					amod = (numBlocks << 24) | b;
					status = SM_Set_HFT_TableSelect_Dispatch(fd_topology, amod, &switchp_addr,
							&hft->Hft.Select[b], sm_config.mkey, switchp, &sm_asyncDispatch);
					if (status != VSTATUS_OK) break;
				}

				if (status != VSTATUS_OK) {
					IB_LOG_ERROR_FMT(__func__, "Failed to setup Hierarchical Table Selects "
							"on switch %s (block %d), node guid " FMT_U64 ", index %d, with rc 0x%.8X",
							sm_nodeDescString(switchp), b, switchp->nodeInfo.NodeGUID, switchp->index, status);
					break;
				}

			} else {
				// Contain tops for FDB, re-write
				amod = hft->TableNum << 20;
				status = SM_Set_HFT_TableControl_Dispatch(fd_topology, amod, &switchp_addr,
									hft->Hft.TableControl, hft->Ports, hft->Ports,
									sm_config.mkey, switchp, &sm_asyncDispatch);
				if (status != VSTATUS_OK) {
					IB_LOG_ERROR_FMT(__func__, "Failed to setup Hierarchical Table Control (%d) "
							"on switch %s, node guid " FMT_U64 ", index %d, with rc 0x%.8X", hft->TableNum,
							sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID, switchp->index, status);
					break;
				}
			}
		}
	}
	if (sm_config.sm_debug_perf) {
		vs_time_get(&eTime);
		hftControlTime += eTime-sTime;
		vs_time_get(&sTime);
	}

	// write the smlid and local cport route blocks
	if (!topop->routingModule->funcs.override_in_use() || switchp->smlidHftTable < lastTable) {
		for (hft = switchp->hft[STL_HFT_ROUTE_DATA]; hft; hft=hft->next) {
			if (hft->TableNum == switchp->smlidHftTable) {
				amod = (1 << 24) | (hft->TableNum << 20) | switchp->smlidHftBlock;
				status = SM_Set_HFT(fd_topology, amod, &switchp_addr,
								&hft->Hft.Routes[switchp->smlidHftBlock],
								hft->Ports, hft->Ports, sm_config.mkey);
				if (sm_config.sm_debug_routing)
					IB_LOG_INFINI_INFO_FMT(__func__, "%s writing smlid%s table %d", sm_nodeDescString(switchp),
						(switchp->localHftTable == switchp->smlidHftTable) ? "/local": "", switchp->smlidHftTable);

				if (status != VSTATUS_OK) {
					IB_LOG_ERROR_FMT(__func__, "Failed to setup Hierarchical Forwarding "
						"Table %d smlid route on switch %s, node guid "
						FMT_U64 ", index %d, with rc 0x%.8X", hft->TableNum,
						sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID, switchp->index, status);
					break;
				}
			}
		}
	}

	// check if override is being used for min writes
	if (topop->routingModule->funcs.override_in_use() &&
		(switchp->smlidHftTable == lastTable || switchp->localHftTable == lastTable)) {

		for (hft = switchp->dirty.HftOverrides; hft; hft=hft->next) {
			if (bcamOverride) {
				amod = (MIN(STL_NUM_HFT_BCAM_OVERRIDES_PER_DRSMP, hft->TableSize)) << 24;
				// write first block - assumes both in first block
				status = SM_Set_HFT_BCAM_Override_Dispatch(fd_topology, amod, &switchp_addr,
									&hft->BcamOverridesMask, hft->Hft.BcamOverrides, hft->Ports, hft->Ports,
									sm_config.mkey, switchp, &sm_asyncDispatch);
				if (sm_config.sm_debug_routing)
					IB_LOG_INFINI_INFO_FMT(__func__, "%s writing smlid/local BCAM override %d/%d", sm_nodeDescString(switchp),
							switchp->smlidHftBlock, switchp->localHftBlock);
				if (status != VSTATUS_OK) {
					IB_LOG_ERROR_FMT(__func__, "Failed to setup Hierarchical BCAM Overrides "
								"on switch %s, node guid " FMT_U64 ", index %d, with rc 0x%.8X",
								sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID, switchp->index, status);
				}
			} else {
				amod = (MIN(STL_NUM_HFT_OVERRIDES_PER_DRSMP, hft->TableSize)) << 24;
				// write first block - assumes both in first block
				status = SM_Set_HFT_Override_Dispatch(fd_topology, amod, &switchp_addr,
									hft->Hft.Overrides, hft->Ports, hft->Ports,
									sm_config.mkey, switchp, &sm_asyncDispatch);
				if (sm_config.sm_debug_routing)
					IB_LOG_INFINI_INFO_FMT(__func__, "%s writing smlid/local override %d/%d", sm_nodeDescString(switchp),
							switchp->smlidHftBlock, switchp->localHftBlock);
				if (status != VSTATUS_OK) {
					IB_LOG_ERROR_FMT(__func__, "Failed to setup Hierarchical Overrides "
								"on switch %s, node guid " FMT_U64 ", index %d, with rc 0x%.8X",
								sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID, switchp->index, status);
				}
			}
		}
	}

	if ((!topop->routingModule->funcs.override_in_use() || switchp->localHftTable < lastTable) &&
		(switchp->localHftTable != switchp->smlidHftTable ||
		 switchp->localHftBlock != switchp->smlidHftBlock)) {
		// write the local cport route blocks

		for (hft = switchp->hft[STL_HFT_ROUTE_DATA]; hft; hft=hft->next) {
			if (hft->TableNum == switchp->localHftTable) {
				amod = (1 << 24) | (hft->TableNum << 20) | switchp->localHftBlock;
				status = SM_Set_HFT_Dispatch(fd_topology, amod, &switchp_addr,
										&hft->Hft.Routes[switchp->localHftBlock], hft->Ports, hft->Ports,
										sm_config.mkey, switchp, &sm_asyncDispatch);
				if (sm_config.sm_debug_routing)
					IB_LOG_INFINI_INFO_FMT(__func__, "%s writing local table %d", sm_nodeDescString(switchp), switchp->localHftTable);
				if (status != VSTATUS_OK) {
					IB_LOG_ERROR_FMT(__func__, "Failed to setup Hierarchical Forwarding "
				 		"Table %d cport route on switch %s, node guid "
				 		FMT_U64 ", index %d, with rc 0x%.8X", hft->TableNum,
				 		sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID, switchp->index, status);
					break;
				}
			}
		}
	}

	if (sm_config.sm_debug_perf) {
		vs_time_get(&eTime);
		hftMinimalWriteTime += eTime-sTime;
	}

	if (status != VSTATUS_OK) {
		sm_dispatch_clear(&sm_asyncDispatch);
	} else {
		status = sm_dispatch_wait(&sm_asyncDispatch);
		if (status != VSTATUS_OK) {
			sm_dispatch_clear(&sm_asyncDispatch);
			IB_LOG_INFINI_INFORC
				("sm_routing_func_write_minimal_hft_blocks: failed to service the dispatch queue for HFT programming rc:", status);
		}
	}

	return status;
}

Status_t
sm_routing_func_write_full_hfts_LR(Topology_t * topop, SwitchList_t * swlist, int rebalance)
{
	SwitchList_t *sw;
	Status_t hstatus;
	Status_t status = VSTATUS_OK;

	for_switch_list_switches(swlist, sw) {
		if (bitset_test(&old_switchesInUse, sw->switchp->swIdx) &&
			!sm_config.force_rebalance && !rebalance)
				continue;

		if ((hstatus = sm_send_hfts(topop, sw->switchp)) != VSTATUS_OK) {
			status = hstatus;
		}
	}
	return status;
}

static Status_t
_copy_routing_hfts(Node_t *switchp, Node_t *oldSwitchp, int section)
{
	Status_t 			s = VSTATUS_OK;
	int					totalSize;
	STL_HFT_DATA		*hft, *oldHft, *lastHft;

	// Copy HFTs
	lastHft = NULL;

	if (switchp->hft[section]) {
		IB_LOG_ERROR_FMT(__func__, "routing table %d already set up for: %s",
			section, sm_nodeDescString(switchp));
		return s;
	}

	for (oldHft = oldSwitchp->hft[section]; oldHft; oldHft=oldHft->next) {
		s = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *) &hft);
		if (s!= VSTATUS_OK) return s;

		// copy meta-data
		memcpy(hft, oldHft, sizeof(STL_HFT_DATA));

		// Clear pointers in old topology
		hft->next = NULL;
		hft->Hft.HftPtr = NULL;

		// link in order
		if (!lastHft) {
			switchp->hft[section] = hft;
		} else {
			lastHft->next = hft;
		}
		lastHft = hft;

		if (oldHft->Hft.HftPtr) {
			switch (section) {
			case STL_HFT_TABLE_CONTROL_DATA:
				totalSize = sizeof(STL_HFT_TBL_CONTROL);
				break;
			case STL_HFT_SELECT_DATA:
				totalSize = sizeof(STL_HFT_SELECT)*hft->TableSize;
				break;
			case STL_HFT_CONTROL_DATA:
				totalSize = sizeof(STL_HIERARCHICAL_CONTROL);
				break;
			case STL_HFT_ROUTE_DATA:
				totalSize = STL_HFT_BLOCKS(hft->TableSize, OPORTS_PER_BLOCK) * sizeof(STL_HFT_BLK);
				break;
			case STL_HFT_OVERRIDE_DATA:
				totalSize = sizeof(STL_HFT_OVERRIDE)*switchp->switchInfo.HierarchicalOverrideCap;
				break;
			case STL_HFT_BCAM_OVERRIDE_DATA:
				totalSize = sizeof(STL_HFT_BCAM_OVERRIDE)*switchp->switchInfo.HierarchicalOverrideCap;
				break;
			default:
				IB_LOG_ERROR_FMT(__func__, "Unknown HFT attribute data.");
				return VSTATUS_ILLPARM;
			}
			s = vs_pool_alloc(&sm_pool, totalSize, (void *) &hft->Hft.HftPtr);
			if (s!= VSTATUS_OK) return s;
			memcpy(hft->Hft.HftPtr, oldHft->Hft.HftPtr, totalSize);
		}
	}
	return VSTATUS_OK;
}

Status_t
sm_routing_func_copy_routing_hfts(Topology_t *src_topop, Topology_t *dst_topop)
{
	Status_t 			s = VSTATUS_OK;
	Node_t   			*switchp, *oldSwitchp;
	int					section;

	for_all_switch_nodes(dst_topop, switchp) {
		if (switchp->switchInfo.RoutingMode.Enabled != STL_ROUTE_HIERARCHICAL) {
			IB_LOG_ERROR_FMT(__func__, "switch doesn't support hft: %s",
				   sm_nodeDescString(switchp));
			continue;
		}

		oldSwitchp = sm_find_guid(src_topop, switchp->nodeInfo.NodeGUID);
		if (!oldSwitchp) {
			IB_LOG_ERROR_FMT(__func__, "no switch in old topology: %s",
				   sm_nodeDescString(switchp));
			continue;
		}

		// Copy all HFTs except route data
		for (section=STL_HFT_CONTROL_DATA; section<STL_HFT_MAX_DATA_TYPES; section++) {
			if (section == STL_HFT_ROUTE_DATA) continue;

			s = _copy_routing_hfts(switchp, oldSwitchp, section);
			if (s!= VSTATUS_OK) return s;
		}

		// Note: we are here because there was not a change in the topology
		// which caused cost matrix to change.  Still need to determine if we
		// have lost redundant ISL or HFI.
		if (switchp->initPorts.nset_m ||
	   		!bitset_equal(&switchp->activePorts, &oldSwitchp->activePorts)) {
			// Active ports changed or moved, handle local change.
			if (dst_topop->routingModule->funcs.handle_fabric_change(dst_topop, oldSwitchp, switchp)) {
				// Note: this may be insufficient for some routing methods, revisit
				IB_LOG_INFINI_INFO_FMT(__func__,
					"Handle Fabric Change HFT update for %s", sm_nodeDescString(switchp));
				sm_check_hft_send(dst_topop, switchp);
				continue;
			}
		}

		// Copy HFT route data
		s = _copy_routing_hfts(switchp, oldSwitchp, STL_HFT_ROUTE_DATA);
		if (s!= VSTATUS_OK) return s;
	}

	return VSTATUS_OK;
}

