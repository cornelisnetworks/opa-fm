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

//===========================================================================//
//																		     //
// FILE NAME															     //
//    sm_partMgr.c														     //
//																		     //
// DESCRIPTION															     //
//    This file contains the SM Partition Management routines.				 //
//									    									 //
//===========================================================================//

#include "sm_l.h"
#include "sa_l.h"

#ifdef IB_STACK_OPENIB
#include "mal_g.h"
#endif


static uint16_t defaultPKeys[SM_PKEYS] = { STL_DEFAULT_APP_PKEY, STL_DEFAULT_PKEY };

static boolean sm_use_one_mngnt_pkey(Node_t *nodep, Port_t *portp)
{
#if 0
	/*
	 * WORKAROUND: compile-time switch to two management PKEY entries
	 *
	 * This is a temporary workaround to force the usage of the legacy method, to
	 * insert two management pkey entries into the PKey Table.  This workaround will
	 * be used, until support for a single management pkey entry has been
	 * implemented in all software components (i.e., JKR/CYR Host Driver,
	 * MYR switch firmware, etc.).
	 */
	// Currently JKR and CYR HFIs have 2 ports, and WFR HFI (opa100) has 1 port. 
	// If a future next-gen HFI has a single port, then a node specific
	// capability bit for management pkey support will need to be created for CAs.
	if ((nodep->nodeInfo.NodeType == NI_TYPE_CA && nodep->nodeInfo.NumPorts > 1) ||
		(nodep->nodeInfo.NodeType == NI_TYPE_SWITCH &&
		((portp) && (portp->index > 0 && nodep->switchInfo.CapabilityMask.s.IsFineGrainedSupported)))) {
		return TRUE;
	}
#endif	/* WORKAROUND */

	return FALSE;
}

#define SET_PORT_STL_PKEY(single, key1, key2) { \
			pkeyEntry1[STL_DEFAULT_CLIENT_PKEY_IDX].AsReg16 = (single) ? 0 : key1; \
			pkeyEntry2[STL_DEFAULT_CLIENT_PKEY_IDX].AsReg16 = (single) ? 0 : key1; \
			pkeyEntry1[STL_DEFAULT_FM_PKEY_IDX].AsReg16 = key2; \
			pkeyEntry2[STL_DEFAULT_FM_PKEY_IDX].AsReg16 = key2; \
}

typedef struct {
	uint64_t	nodeGUID;
	uint8_t		portIndex;
} set_pkey_context_t;

//----------------------------------------------------------------------------//
static void sm_set_port_stl_mngnt_pkey(Node_t *nodep, Port_t *portp, uint16_t pkey,
									   STL_PKEY_ELEMENT *pkeyEntry1, STL_PKEY_ELEMENT *pkeyEntry2)
{
	uint8_t singleMgtKey = sm_use_one_mngnt_pkey(nodep, portp);

    // Section 15.4.2 Switch of the STL Volume 1g1 Specification:
    // Port 0 is a special "internal port" inside a switch ASIC which is not externally accessible. This port is the
    // path to the firmware inside the switch and is where the switch management agents reside. Port 0 is
    // inside the fabric trust boundary, as such it can send packets with P_Key M, and is required to as part of
    // passing along a directed route SMA request. Port 0 is trusted not to abuse this capability.
    //
    // There is also a concept of "Enhanced Port 0" which is a port 0 which may have additional capabilities.
    // For example, the management card in a switch might be "Enhanced Port 0"on the switch ASIC, in
    // which case the management card can participate in more advanced protocols such as IPoIB, etc. Such
    // management card is still inside the trust boundary and is running more sophisticated switch firmware.
    if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH &&
        portp->index == 0 &&
        !nodep->switchInfo.u2.s.EnhancedPort0) {
        // set pkeys for Switch Port 0
        SET_PORT_STL_PKEY(singleMgtKey, 0, STL_DEFAULT_FM_PKEY);
    } else if (PKEY_TYPE(pkey) != PKEY_TYPE_FULL) {
		// set pkeys for non-managed node 
		SET_PORT_STL_PKEY(singleMgtKey, STL_DEFAULT_CLIENT_PKEY, 0);
	} else {
		// set pkeys for managed node
		if ((nodep->nodeInfo.NodeType == NI_TYPE_CA) ||
			(nodep->nodeInfo.NodeType == NI_TYPE_SWITCH && (portp->index == 0 && nodep->switchInfo.u2.s.EnhancedPort0))) {
			// HFIs and switches with enhancedPort0 enabled
			SET_PORT_STL_PKEY(singleMgtKey, STL_DEFAULT_CLIENT_PKEY, STL_DEFAULT_FM_PKEY);
			if ((nodep->index == 0) && (portp->index == sm_config.port)) {
				if (sm_use_one_mngnt_pkey(nodep, portp)) {		
					// Full-management capabilities only requires the FM PKey.
					setPKey(STL_DEFAULT_FM_PKEY_IDX, STL_DEFAULT_FM_PKEY, 0);
				} else {
					setPKey(STL_DEFAULT_CLIENT_PKEY_IDX, STL_DEFAULT_CLIENT_PKEY, 0);
					setPKey(STL_DEFAULT_FM_PKEY_IDX, STL_DEFAULT_FM_PKEY, 0);
				}
			}
		} else {
			// switches connected to managed HFIs
			SET_PORT_STL_PKEY(singleMgtKey, 0, STL_DEFAULT_FM_PKEY);
		}
	}
}

// sm_truncate_Pkeys()
// - Truncates the SMA and SA Pkey tables for the given capacities, while preserving management
//   pkey entries.
//
//   Parameters:
//     pkeyCap - Capacity of pkey table on the SMA we will be generating for
//     pkeyCnt - Current size of SMA and SA PKey Tables
//     sma_pkey - Pointer to SMA PKey table we need to truncate
//     sa_pkey - Pointer to SA PKey table we need to truncate
//
static void
sm_truncate_Pkeys(Port_t *portp, int pkeyCap, int pkeyCnt, STL_PKEY_ELEMENT *sma_pkey, STL_PKEY_ELEMENT *sa_pkey)
{
	uint8_t pkeys;
	uint16_t pkey;
	boolean defaultDefined = FALSE;

	
	for (pkeys=0; pkeys<pkeyCap; pkeys++) {
		if (PKEY_VALUE(sma_pkey[pkeys].AsReg16) == DEFAULT_PKEY) {
			defaultDefined = TRUE;
		}
	}

	pkey = DEFAULT_PKEY;
	for (pkeys=pkeyCap; pkeys<pkeyCnt; pkeys++) {
		if (PKEY_VALUE(sma_pkey[pkeys].AsReg16) == DEFAULT_PKEY) {
			pkey = sma_pkey[pkeys].AsReg16;
		}
		bitset_clear(&portp->portData->pkey_idxs, pkeys);
		sma_pkey[pkeys].AsReg16 = 0;
		sa_pkey[pkeys].AsReg16 = 0;
	}

	if (!defaultDefined) {
		sma_pkey[pkeyCap-1].AsReg16 = pkey;
		sa_pkey[pkeyCap-1].AsReg16 = pkey;
	}
}

// sm_revise_vf_memberships()
// - Removes a port from VirtualFabrics it no longer belongs to based on its pkey table
//   contents. Will additionally remove the containing node's memberships to the VF if the
//   given port was the ONLY port of the node in said VF.
//
//   Parameters:
//     portData - Pointer to the port data structure of the port we're working on
//     pkeyTable - Pointer to pkey table we will use as basis for membership
//     pkeyCnt   - Size of the given pkey table
//     VirtualFabrics - Pointer to SM VirtualFabrics object.
static void
sm_revise_vf_memberships(PortData_t *portData, STL_PKEY_ELEMENT *pkeyTable, unsigned int pkeyCnt, VirtualFabrics_t *VirtualFabrics)
{
	Node_t *nodep = portData->nodePtr;
	unsigned int vf, i;

	for (vf=0; vf < VirtualFabrics->number_of_vfs_all; vf++) {
		if (VirtualFabrics->v_fabric_all[vf].standby) continue;

		if (bitset_test(&portData->vfMember, vf)) {
			const uint16_t current_pkey = PKEY_VALUE(VirtualFabrics->v_fabric_all[vf].pkey);
			boolean removed = TRUE;

			for (i = 0; i < pkeyCnt; ++i) {
				if (PKEY_VALUE(pkeyTable[i].AsReg16) == current_pkey) {
					removed = FALSE;
					break;
				}
			}

			if (removed) {
				Port_t *current;
				boolean found = FALSE;

				bitset_clear(&portData->vfMember, vf);
				bitset_clear(&portData->fullPKeyMember, vf);

				// Check if we were the only port on this node with this VF membership.
				for_all_ports(nodep, current) {
					if (!sm_valid_port(current) || current->state <= IB_PORT_DOWN || current->portData == portData)
						continue;
					else if (bitset_test(&current->portData->vfMember, vf)) {
						found = TRUE;
						break;
					}
				}

				if (!found) {
					bitset_clear(&nodep->vfMember, vf);
					bitset_clear(&nodep->fullPKeyMember, vf);
				}
			}
		}
	}
}

static inline void
VfMapped(bitset_t *list, VirtualFabrics_t *VirtualFabrics, int vfIdx, uint16_t *vlHighLimit, uint8_t *enforcePkey)
{
	VF_t *vf = &VirtualFabrics->v_fabric_all[vfIdx];
	QosConfig_t *qos = &VirtualFabrics->qos_all[vf->qos_index];

	if (enforcePkey && vf->security)
		*enforcePkey = 1;
	if (qos->qos_enable && qos->priority) {
		*vlHighLimit = *vlHighLimit + 1;
	}
	bitset_clear(list, vfIdx);
}

static boolean
_pkey_full(bitset_t *full, bitset_t *exclude, int vf)
{
	return bitset_test(full, vf) && !(exclude && bitset_test(exclude, vf));
}

// sm_compute_portPkeys()
// - Computes the actual SMA PKey table and SA Pkey table for a given port.
//
//   Parameters:
//     nodep - Node we're computing PKey tables for
//	   portp - Port we're computing PKey tables for
//     linkedNodep - neighbor node
//     linkedPortp - neighbor port
//	   VirtualFabrics - Pointer to VirtualFabrics structure
//	   sma_pkey - Pointer to where we should write SMA PKey table
//	   sa_pkey - Pointer to where we should write SA PKey table
//	   vlHighLimit - Pointer to vlHighlimit **INCLUDED FOR OPTIMIZATION
//	   enforcePkey - Pointer to pkey enforcement flag **INCLUDED FOR OPTIMIZATION
//
// Returns:
//	   Limit of in-use entries in sma_pkey and sa_pkey.
//
// Note: vlHighLimit and enforcePkey have little to do with computing port Pkeys, but are
//       included here to prevent looping over VirtualFabric structures excessively.
//
static int
sm_compute_portPkeys(Node_t *nodep, Port_t *portp, Node_t *linkedNodep, Port_t *linkedPortp,
					VirtualFabrics_t *VirtualFabrics, STL_PKEY_ELEMENT *sma_pkey,
					STL_PKEY_ELEMENT *sa_pkey, uint16_t *vlHighLimit, uint8_t *enforcePkey)
{
	int pkIdx, vfIdx, vfLoop;
	uint16_t pk;
	boolean fullMgmt = FALSE;
	bitset_t *vfMember, *fullPKeyMember, *vportOnlyFull = NULL;
	bitset_t unmappedVfs;
	int cap; 		// Size of this PKey table
	int freePkeys;	// Number of PKeys slots we can use
	char *nodeName = NULL;
	Guid_t nodeGuid;
	uint8_t portNum;
	Port_t *portForLog;
	int missedVfs = 0;

	bitset_clear_all(&portp->portData->pkey_idxs);
	// Mark the management slots as in-use so we don't put anything else there
	bitset_set(&portp->portData->pkey_idxs,STL_DEFAULT_CLIENT_PKEY_IDX);
	bitset_set(&portp->portData->pkey_idxs,STL_DEFAULT_FM_PKEY_IDX);

	// Interswitch links only have management pkeys (and no enforcement)
	if (portp->portData->isIsl)
		goto management_pkeys;

	// If this is a switch port (not port 0), then
	// calculate PKeys based on the attached HFI VF membership
	// Don't use more PKeys then the minimum of this port and
	// the neighbor port (freePkeys). However, we can use any
	// Pkey index up to cap (cap is always less than or equal
	// to starting freePkeys)
	if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH && !is_swport0(portp)) {
		cap = nodep->switchInfo.PartitionEnforcementCap;
		freePkeys = MIN(nodep->switchInfo.PartitionEnforcementCap,linkedNodep->nodeInfo.PartitionCap);
		vfMember = &linkedPortp->portData->vfMember;
		fullPKeyMember = &linkedPortp->portData->fullPKeyMember;
		nodeName = sm_nodeDescString(linkedNodep);
		nodeGuid = linkedNodep->nodeInfo.NodeGUID;
		portNum = linkedPortp->index;
		portForLog = linkedPortp;
	} else {
		if (is_swport0(portp)) {
			cap = freePkeys = nodep->nodeInfo.PartitionCap;
		} else if (linkedNodep->nodeInfo.NodeType != NI_TYPE_SWITCH) {
			// Back-to-back HFIs
			cap = nodep->nodeInfo.PartitionCap;
			freePkeys = MIN(nodep->nodeInfo.PartitionCap,linkedNodep->nodeInfo.PartitionCap);
		} else {
			cap = nodep->nodeInfo.PartitionCap;
			freePkeys = MIN(nodep->nodeInfo.PartitionCap,linkedNodep->switchInfo.PartitionEnforcementCap);
		}
		vfMember = &portp->portData->vfMember;
		fullPKeyMember = &portp->portData->fullPKeyMember;
		// Full only for a VPort: the switch port must admit Limited peers
		// of that VPort, but the parent's own entry stays Limited.
		vportOnlyFull = &portp->portData->vportOnlyFullMember;
		nodeName = sm_nodeDescString(nodep);
		nodeGuid = nodep->nodeInfo.NodeGUID;
		portNum = portp->index;
		portForLog = portp;
		// We won't be updating enforcePkey if this is an HFI
		enforcePkey = NULL;
	}

	freePkeys -= 2;

	// Keep track of the VFs that we need to map PKeys for
	bitset_init(&sm_pool, &unmappedVfs, bitset_nbits(vfMember));
	bitset_copy(&unmappedVfs, vfMember);

	for (vfIdx = 0; (vfIdx = bitset_find_next_one(&unmappedVfs, vfIdx)) != -1; vfIdx++) {
		boolean full_member = FALSE;

		// Find the pk we want to add to the table
		pk = PKEY_VALUE(VirtualFabrics->v_fabric_all[vfIdx].pkey);

		// If we are a full member of this VF or if we are a limited member of a non-security VF
		if (_pkey_full(fullPKeyMember, vportOnlyFull, vfIdx) || PKEY_TYPE(VirtualFabrics->v_fabric_all[vfIdx].pkey))
			full_member = TRUE;

		// Management pkeys are handled special
		if (pk == DEFAULT_PKEY) {
			if (full_member) fullMgmt = TRUE;
			VfMapped(&unmappedVfs, VirtualFabrics, vfIdx, vlHighLimit, enforcePkey);
			continue;
		}

		/* Need to add pk to port. See if there is room */
		pkIdx = bitset_find_first_zero(&portp->portData->pkey_idxs);
		if (pkIdx == -1 || !freePkeys) {
			bitset_clear(&unmappedVfs, vfIdx);
			bitset_clear(vfMember, vfIdx);
			bitset_clear(fullPKeyMember, vfIdx);
			missedVfs++;
			continue;
		}

		VfMapped(&unmappedVfs, VirtualFabrics, vfIdx, vlHighLimit, enforcePkey);
		// See if any other VFs use the same pkey
		for (vfLoop = vfIdx+1; (vfLoop = bitset_find_next_one(&unmappedVfs, vfLoop)) != -1; vfLoop++) {
			if (pk == PKEY_VALUE(VirtualFabrics->v_fabric_all[vfLoop].pkey)) {
				// If we are a full member of this VF or if we are a limited member of a non-security VF
				if (_pkey_full(fullPKeyMember, vportOnlyFull, vfLoop) || PKEY_TYPE(VirtualFabrics->v_fabric_all[vfLoop].pkey))
					full_member = TRUE;
				// Processed this VF's pkey, don't have to process it later.
				VfMapped(&unmappedVfs, VirtualFabrics, vfLoop, vlHighLimit, enforcePkey);
			}
		}
		// Store the pkey. Update the in-use indexes.
		bitset_set(&portp->portData->pkey_idxs,pkIdx);
		if (full_member) pk |= FULL_MEMBER;
		sma_pkey[pkIdx].AsReg16 = pk;
		sa_pkey[pkIdx].AsReg16 = pk;
		freePkeys--;
	}

	if (missedVfs) {
		IB_LOG_WARN_FMT(__func__,
						"Node %s ["FMT_U64":%d"FMT_PN"] Unable to add node "
						"to %d VF%s (too many unique PKEYs defined in VFs), MAX of %d",
						nodeName, nodeGuid, portNum, sm_GetLogPortName(portForLog), missedVfs, (missedVfs>1)?"s":"", cap);
	}

	bitset_free(&unmappedVfs);

management_pkeys:
	// Handle management pkeys
	(void)sm_set_port_stl_mngnt_pkey(nodep, portp, fullMgmt ? STL_DEFAULT_FM_PKEY : STL_DEFAULT_CLIENT_PKEY, sma_pkey, sa_pkey);

	return bitset_find_last_one(&portp->portData->pkey_idxs) + 1;
}

static void
sm_normalize_pkeytable_mngnt_pkeys(Node_t *nodep, Port_t *portp, STL_PKEY_ELEMENT *pkeyTable, uint8_t *enforcePkey)
{
	if ((!portp->portData->isIsl) || (enforcePkey && *enforcePkey)) {
		/* Sanity Check, Make sure at least Default Pkey(s) are present */
		if (nodep->nodeInfo.NodeType == STL_NODE_SW) {
			if (pkeyTable[STL_DEFAULT_CLIENT_PKEY_IDX].AsReg16 == 0)
				pkeyTable[STL_DEFAULT_CLIENT_PKEY_IDX].AsReg16 = STL_DEFAULT_CLIENT_PKEY;
			if (pkeyTable[STL_DEFAULT_FM_PKEY_IDX].AsReg16 == 0)
				pkeyTable[STL_DEFAULT_FM_PKEY_IDX].AsReg16 = STL_DEFAULT_FM_PKEY;
		} else if (pkeyTable[STL_DEFAULT_CLIENT_PKEY_IDX].AsReg16 == 0 &&
			pkeyTable[STL_DEFAULT_FM_PKEY_IDX].AsReg16 == 0) {
			pkeyTable[STL_DEFAULT_CLIENT_PKEY_IDX].AsReg16 = STL_DEFAULT_CLIENT_PKEY;
		}

		if (sm_use_one_mngnt_pkey(nodep, portp)) {
			/* Full-management capabilities only requires the FM PKey. */
			if (pkeyTable[STL_DEFAULT_FM_PKEY_IDX].AsReg16 != 0 &&
				pkeyTable[STL_DEFAULT_CLIENT_PKEY_IDX].AsReg16 != 0) {
				pkeyTable[STL_DEFAULT_CLIENT_PKEY_IDX].AsReg16 = 0;
			}
		}
	}
}

static void sm_set_delayed_pkeys_callback(cntxt_entry_t *cntxt, Status_t status, void *data, Mai_t *mad)
{
	set_pkey_context_t *ctx = (set_pkey_context_t *)data;
	Port_t *portp = NULL;
	boolean skip = (sm_config.skipAttributeWrite & SM_SKIP_WRITE_PKEY ? 1 : 0);

	vs_rdlock(&old_topology_lock);
	Node_t *nodep = sm_find_guid(&old_topology, ctx->nodeGUID);
	if(nodep){
		portp = sm_get_port(nodep, ctx->portIndex);
	}

	if (!skip)
		sm_callback_check(cntxt, status, nodep, portp, mad);

	vs_rwunlock(&old_topology_lock);
	vs_pool_free(&sm_pool, ctx);
}

Status_t sm_set_delayed_pkeys(void)
{
	Node_t *nodep;
	Port_t *portp, *lidportp;
	Status_t status;
	set_pkey_context_t *ctx;
	SmpAddr_t addr;
#if defined(IB_STACK_OPENIB)
	boolean refreshDevPort = FALSE;
#endif

	(void)vs_rdlock(&old_topology_lock);

	for_all_nodes(&old_topology, nodep) {
		lidportp = sm_get_node_end_port(nodep);
		if (!sm_valid_port(lidportp)) continue;

		for_all_ports(nodep, portp) {
			if (!sm_valid_port(portp)) continue;
			if (!portp->portData->delayedPkeyWrite) continue;

			smp_addr_set_stl_lr(&old_topology, sm_lid, lidportp->portData->lid, lidportp, &addr);

			/* Sanity Check, Make sure at least Default Pkey(s) are present */
			if (nodep->nodeInfo.NodeType == STL_NODE_SW) {
				if (portp->portData->pPKey[STL_DEFAULT_CLIENT_PKEY_IDX].AsReg16 == 0)
					portp->portData->pPKey[STL_DEFAULT_CLIENT_PKEY_IDX].AsReg16 = STL_DEFAULT_CLIENT_PKEY;
				if (portp->portData->pPKey[STL_DEFAULT_FM_PKEY_IDX].AsReg16 == 0)
					portp->portData->pPKey[STL_DEFAULT_FM_PKEY_IDX].AsReg16 = STL_DEFAULT_FM_PKEY;
			} else if (portp->portData->pPKey[STL_DEFAULT_CLIENT_PKEY_IDX].AsReg16 == 0 &&
				portp->portData->pPKey[STL_DEFAULT_FM_PKEY_IDX].AsReg16 == 0) {
				portp->portData->pPKey[STL_DEFAULT_CLIENT_PKEY_IDX].AsReg16 = STL_DEFAULT_CLIENT_PKEY;
			}

			if (sm_use_one_mngnt_pkey(nodep, portp)) {		
				/* Full-management capabilities only requires the FM PKey. */
				if (portp->portData->pPKey[STL_DEFAULT_FM_PKEY_IDX].AsReg16 != 0 &&
					portp->portData->pPKey[STL_DEFAULT_CLIENT_PKEY_IDX].AsReg16 != 0) {
					portp->portData->pPKey[STL_DEFAULT_CLIENT_PKEY_IDX].AsReg16 = 0;
				}
			}

			uint32_t amod;
			uint16_t currPkeyBlkNum, currPkey;
			uint16_t numPkeys = bitset_find_last_one(&portp->portData->pkey_idxs) + 1;

			/* Also cover removed entries (see sm_set_portPkey()) so they are zeroed. */
			numPkeys = MAX(numPkeys, portp->portData->delayedPkeyWriteCnt);

			for_all_pkey_tbl_blks(currPkey, currPkeyBlkNum, numPkeys, status) {
				/* Allocate context for dispatch callback function. */
				status = vs_pool_alloc(&sm_pool, sizeof(set_pkey_context_t), (void**) &ctx);
				if (status != VSTATUS_OK) {
					IB_LOG_ERROR_FMT(__func__,
							"Failed to allocate memory for set_pkey_context, rc: %s",
							cs_convert_status(status));
					sm_dispatch_clear(&sm_asyncDispatch);
					(void)vs_rwunlock(&old_topology_lock);
					return status;
				}

				ctx->nodeGUID = nodep->nodeInfo.NodeGUID;
				ctx->portIndex = portp->index;

				/* Set Attribute Modifier */
				(void)sm_get_port_pkey_table_amod(portp->index, currPkey, currPkeyBlkNum, numPkeys, &amod);

				status = SM_Set_PKeyTable_Dispatch(fd_topology, amod, &addr,
					(STL_PARTITION_TABLE *)&portp->portData->pPKey[currPkey].AsReg16, sm_config.mkey,
					nodep, &sm_asyncDispatch, sm_set_delayed_pkeys_callback, ctx);

				if (status != VSTATUS_OK) {
					vs_pool_free(&sm_pool, ctx);
					IB_LOG_ERROR_FMT(__func__,
						"Failed to Send Set PkeyTable (Additions) on port %u of node %s nodeGuid "FMT_U64": %s",
						portp->index, sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID, cs_convert_status(status));

					// Process next port
					break;
				}
			} // for_all_pkey_tbl_blks

#if defined(IB_STACK_OPENIB)
			/* If Set(PkeyTable) was sent to local HFI, then refresh port */
			if ((nodep->index == 0) && (portp->index == sm_config.port)) {
				refreshDevPort = TRUE;
			}
#endif
		} // for_all_ports
	} // for_all_nodes

	(void)vs_rwunlock(&old_topology_lock);

	status = sm_dispatch_wait(&sm_asyncDispatch);
	if (status != VSTATUS_OK) {
		sm_dispatch_clear(&sm_asyncDispatch);
		IB_LOG_INFINI_INFO_FMT(__func__,
			"Failed to wait on the dispatch queue for Client Reregistration rc: %s",
			cs_convert_status(status));
	}

#if defined(IB_STACK_OPENIB)
	if (refreshDevPort) {
		IB_LOG_INFINI_INFO0("sm pkey table refresh");
		status = ib_refresh_devport();
		if (status != VSTATUS_OK) {
			IB_LOG_ERRORRC("cannot refresh sm pkeys rc:", status);
		}
	}
#endif

	return status;
}

void
sm_get_port_pkey_table_amod(const uint8_t portIndex, uint16_t currPkey,
							uint16_t currPkeyBlkNum, uint16_t pkeyCap, uint32_t * amodp)
{
	size_t pkeyBlkCnt;

	*amodp = 0;
	if (currPkey + NUM_PKEYS_PER_MAD <= pkeyCap) {
		pkeyBlkCnt = NUM_PKEY_ELEMENTS_BLOCK_PER_MAD;
	} else {
		pkeyBlkCnt = (pkeyCap - currPkey) / NUM_PKEY_ELEMENTS_BLOCK;
		if ((pkeyCap - currPkey) % NUM_PKEY_ELEMENTS_BLOCK)
			pkeyBlkCnt++;
	}

	// PKey Table AMOD Format: NNNN NNNN PPPP PPPP 0000 0BBB BBBB BBBB
	*amodp = ((0xff & pkeyBlkCnt)<<24) | (portIndex<<16) | (currPkeyBlkNum);
}

Status_t
sm_set_portPkey(
	ParallelSweepContext_t *psc, SmMaiHandle_t *fd, Topology_t *topop, Node_t *nodep, Port_t *portp, Node_t *linkedNodep, Port_t *linkedPortp,
	SmpAddr_t *addr, uint8_t *enforcePkey, uint16_t	*vlHighLimit)
{
	Status_t		status=VSTATUS_OK;
#ifdef __VXWORKS__
	STL_PKEY_ELEMENT *otherPkey, *pkeyTable;
#else
	STL_PKEY_ELEMENT	otherPkey[SM_PKEYS] = {{0}};
	STL_PKEY_ELEMENT	pkeyTable[SM_PKEYS] = {{0}};
#endif /* __VXWORKS__ */
	int			pkeyCap=0;
	int			pkeyEntryCntr=0;
	static int	pkeyExceededAlarm=0;
	uint16_t	pkeyWriteCnt;

	/* Set up the pkey port table */
#ifdef __VXWORKS__
	pkeyTable = (STL_PKEY_ELEMENT*)topop->pad;
	otherPkey = &(((STL_PKEY_ELEMENT*)topop->pad)[SM_PKEYS]);
	memset(topop->pad, 0, 2 * sizeof(PKey_t) * SM_PKEYS);
#endif /* __VXWORKS__*/
	*vlHighLimit = 0;

	VirtualFabrics_t *VirtualFabrics = topop->vfs_ptr;

	pkeyEntryCntr = sm_compute_portPkeys(nodep, portp, linkedNodep, linkedPortp, VirtualFabrics, pkeyTable,
					otherPkey, vlHighLimit, enforcePkey);

	/* 
     * IB spec 10.9.2 C10-120 requirement - switch external ports won't 
     * have pkey tables if switchInfo->enforcementcap is zero, so don't ask
     */
	if (is_hfiport(portp) ||
		(portp->index == 0 && nodep->nodeInfo.PartitionCap) ||
		(portp->index > 0 && nodep->switchInfo.PartitionEnforcementCap))
	{
		/* for switch port0 and FIs, partitionCap is in nodep->nodeInfo.PartitionCap 
		 * Otherwise, for switch external ports, use switchInfo->partCap.
		 */
		if ( is_swport0(portp) || is_hfiport(portp) )
			pkeyCap = nodep->nodeInfo.PartitionCap;
		else
			pkeyCap = nodep->switchInfo.PartitionEnforcementCap;

		/* non-ISL (i.e. SW<->HFI, HFI<->HFI) links should not use more pkeys than their neighbor. */
		if (linkedPortp && !portp->portData->isIsl)
			pkeyCap = MIN(pkeyCap, linkedPortp->portData->nodePtr->nodeInfo.PartitionCap);

		/* STL requires at least 2 entries for non-mgmt. HFIs and 3 for switch port 0 and mgmt. HFIs. */
		/* It is generalizing, but we could safely say 3 is the min for all end points. */
		if (pkeyCap < STL_MIN_PKEY_COUNT) {
			IB_LOG_ERROR_FMT(__func__,
					"Node %s ["FMT_U64":%d"FMT_PN"] invalid partition cap = %d",
					sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID, portp->index, sm_GetLogPortName(portp), pkeyCap);
			return VSTATUS_BAD;
		}

		if (pkeyCap < pkeyEntryCntr) {
			if (*enforcePkey) {
				*enforcePkey = 0;
				if (pkeyExceededAlarm++ < 20) {
					IB_LOG_ERROR_FMT(__func__,
						"Switch %s ["FMT_U64":%d"FMT_PN"] partition cap = %d, pkeys configured for use = %d on remote FI port, no enforcement",
						sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID, portp->index, sm_GetLogPortName(portp), pkeyCap, pkeyEntryCntr);
				}
			} else if (pkeyExceededAlarm++ < 20) {
				IB_LOG_ERROR_FMT(__func__,
						"Node %s ["FMT_U64":%d"FMT_PN"] partition cap = %d, pkeys configured for use = %d, truncating pkey table, "
						"Virtual Fabric memberships may be affected!",
						sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID, portp->index, sm_GetLogPortName(portp), pkeyCap, pkeyEntryCntr);
			}

			sm_truncate_Pkeys(portp, pkeyCap, pkeyEntryCntr, pkeyTable, otherPkey);
			sm_revise_vf_memberships(portp->portData, pkeyTable, pkeyCap, VirtualFabrics);

		}
		IB_LOG_DEBUG1_FMT(__func__,
			"Node %s ["FMT_U64":%d"FMT_PN"] partition cap = %d, pkey = 0x%x",
			sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID, portp->index, sm_GetLogPortName(portp), pkeyCap, otherPkey[0].AsReg16);

		if (!portp->portData->current.pkeys) {
			IB_LOG_WARN_FMT(__func__,
				   "Partition Table not current for node %s guid "FMT_U64" port index %d"FMT_PN,
				   sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID, portp->index, sm_GetLogPortName(portp));
			return VSTATUS_BAD;
		}

		if (sm_config.forceAttributeRewrite || nodep->nodeInfo.NodeType == STL_NODE_SW) {
			pkeyWriteCnt = pkeyCap;
		} else {
			int i;

			pkeyWriteCnt = bitset_find_last_one(&portp->portData->pkey_idxs) + 1;
			/*
			 * Cover entries still on the device past the new last index (a
			 * removed vFabric's pkey), so the compare sees them and the write
			 * zeroes them.  Otherwise they survive a reconfig.
			 */
			for (i = MIN(pkeyCap, SM_PKEYS) - 1; i >= (int)pkeyWriteCnt; --i) {
				if (portp->portData->pPKey[i].AsReg16) {
					pkeyWriteCnt = i + 1;
					break;
				}
			}
		}
		
		/* Sanity Check, Make sure at least Default Pkey(s) are present */
		sm_normalize_pkeytable_mngnt_pkeys(nodep, portp, pkeyTable, enforcePkey);
		sm_normalize_pkeytable_mngnt_pkeys(nodep, portp, otherPkey, enforcePkey);

		if (memcmp((void *)portp->portData->pPKey, pkeyTable, pkeyWriteCnt * sizeof(STL_PKEY_ELEMENT)) || sm_config.forceAttributeRewrite) {
			boolean SendUpdateNow = TRUE;
			boolean PkeyTableUpdated = FALSE;

			/* Removed Delayed PkeyWrite Bit */
			portp->portData->delayedPkeyWrite = 0;
			portp->portData->delayedPkeyWriteCnt = pkeyWriteCnt;
			if (!portp->portData->isIsl || *enforcePkey) {
				if (portp->state == IB_PORT_ACTIVE && portp->portData->current.pkeys
				&& nodep->nodeInfo.NodeType == STL_NODE_SW) {
					/* If SW port is active, Delay Additions to pkey table until
					   after Release of topology */
					int i, j, old_cnt = 0;
					boolean isFound;
					PkeyTableUpdated = TRUE;

					memset(pkeyTable, 0, pkeyWriteCnt * sizeof(STL_PKEY_ELEMENT));

					STL_PKEY_ELEMENT *oldpkeys = portp->portData->pPKey;
					for (i = 0; i < pkeyWriteCnt; i++) {
						if (oldpkeys[i].AsReg16) old_cnt++;
					}
					for (i = 0; i < pkeyWriteCnt; i++) {
						isFound = FALSE;
						if (otherPkey[i].AsReg16 == 0) continue;

						for (j = 0; j < pkeyWriteCnt; j++) {
							// If Pkey Changed removed from Set and set delayed Write
							if (otherPkey[i].AsReg16 == oldpkeys[j].AsReg16) {
								isFound = TRUE;
								pkeyTable[j].AsReg16 = oldpkeys[j].AsReg16;
								old_cnt--;
								if (i != j) {
									/* Pkey Found in Different Location, will need delayed write */
									portp->portData->delayedPkeyWrite = 1;
								}
								break;
							}
						}
						if (!isFound) {
							/* Pkey Not Found in old table, will need delayed write */
							pkeyTable[i].AsReg16 = 0;
							portp->portData->delayedPkeyWrite = 1;
						}
					} // for all new pkeys

					/* If there are no pkeys left in OLD, then we don not need
					   to send pkeys now */
					if (old_cnt <= 0) {
						SendUpdateNow = FALSE;
					}
				} else if (portp->state == IB_PORT_ACTIVE) {
					/* If port is Active, but does not fall into the above block,
					 * then delay write of the full table and send nothing now.
					 * HFIs should always be delayed if Active.
					 */
					SendUpdateNow = FALSE;
					portp->portData->delayedPkeyWrite = 1;
				}

				if (SendUpdateNow) {
					/* Re-normalize after scratch table rebuild — memset above
					 * zeroed management keys.
					 */
					if (PkeyTableUpdated) {
						/* Sanity Check, Make sure at least Default Pkey(s) are present */
						sm_normalize_pkeytable_mngnt_pkeys(nodep, portp, pkeyTable, enforcePkey);
					}

					uint32_t amod;
					uint16_t currPkeyBlkNum, currPkey;

					for_all_pkey_tbl_blks(currPkey, currPkeyBlkNum, pkeyWriteCnt, status) {
						/* Set Attribute Modifier */
						(void)sm_get_port_pkey_table_amod(portp->index, currPkey, currPkeyBlkNum, pkeyWriteCnt, &amod);

						psc_unlock(psc);
						status = SM_Set_PKeyTable(fd ? fd : fd_topology, amod, addr,
							(STL_PARTITION_TABLE *)&pkeyTable[currPkey].AsReg16, sm_config.mkey);
						psc_lock(psc);

						if (status != VSTATUS_OK) {
							IB_LOG_WARN_FMT(__func__,
								   "Failed to set Partition Table for node %s guid "FMT_U64" node index %d port index %d"FMT_PN,
								   sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID, nodep->index, portp->index, sm_GetLogPortName(portp));
							return(status);
						}
					} // for_all_pkey_tbl_blks

#if defined(IB_STACK_OPENIB)
					if ((nodep->index == 0) && (portp->index == sm_config.port)) {
						IB_LOG_INFINI_INFO0("sm pkey table refresh");
						status = ib_refresh_devport();
						if (status != VSTATUS_OK) {
							IB_LOG_ERRORRC("cannot refresh sm pkeys rc:", status);
						}
					}
#endif
				}

				/* SA repo tracks otherPkey (expected/target state), not pkeyTable (scratch/device table).
				 * Both are equivalent at this point, but otherPkey is used here so delayed writes
				 * (sm_set_delayed_pkeys) send the correct target state. See STL-77704.
				 */
				memcpy(portp->portData->pPKey, otherPkey, pkeyWriteCnt * sizeof(STL_PKEY_ELEMENT));
			}

			// For ISLs or ports w/o PKey enforcement, leave SA repository PKey values as they are.
			// Their value should reflect what's actually on the device from an earlier Get(), so they
			// should be PoD PKey values for switch ports.

		} else {
			IB_LOG_DEBUG1_FMT(__func__,
				   "Node %s ["FMT_U64"] Pkey table already setup",
				   sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID);
		}
	}

	return(status);
}

Status_t
sm_set_local_port_pkey(Node_t *nodep, STL_NODE_INFO *nodeInfop)
{
	Status_t status = VSTATUS_OK;
	STL_PKEY_ELEMENT pkeyTable[SM_PKEYS];
	uint8_t	path[64] = {0};
	uint8_t	needsSet = 0;
	uint16_t pkeyCap = nodeInfop->PartitionCap;
	uint16_t currPkeyBlkNum, currPkey;
	uint32_t amod;
	SmpAddr_t addr = SMP_ADDR_CREATE_DR(path);

	memset(pkeyTable, 0, sizeof(pkeyTable));

	/*
	 * Get the PKey Table of the local SM port
	 */
	for_all_pkey_tbl_blks(currPkey, currPkeyBlkNum, pkeyCap, status) {
		/* Set Attribute Modifier */
		(void)sm_get_port_pkey_table_amod(sm_config.port, currPkey, currPkeyBlkNum, pkeyCap, &amod);

		status = SM_Get_PKeyTable(fd_topology, amod, &addr,
			(STL_PARTITION_TABLE *)&pkeyTable[currPkey].AsReg16);

		if (status != VSTATUS_OK) {
			IB_LOG_WARN_FMT(__func__,
				"Failed to get Partition Table for local node guid "FMT_U64" port index %d",
				nodeInfop->NodeGUID, sm_config.port);
			return(status);
		}
	}

	if (pkeyTable[STL_DEFAULT_CLIENT_PKEY_IDX].AsReg16 != STL_DEFAULT_CLIENT_PKEY) {
		pkeyTable[STL_DEFAULT_CLIENT_PKEY_IDX].AsReg16 = STL_DEFAULT_CLIENT_PKEY;
		needsSet = 1;
	}
	if (pkeyTable[STL_DEFAULT_FM_PKEY_IDX].AsReg16 != STL_DEFAULT_FM_PKEY) {
		pkeyTable[STL_DEFAULT_FM_PKEY_IDX].AsReg16 = STL_DEFAULT_FM_PKEY;
		needsSet = 1;
	}

	if (sm_use_one_mngnt_pkey(nodep, NULL)) {
		/* Full-management capabilities only requires the FM PKey. */
		if (pkeyTable[STL_DEFAULT_FM_PKEY_IDX].AsReg16 != 0 &&
			pkeyTable[STL_DEFAULT_CLIENT_PKEY_IDX].AsReg16 != 0) {
			pkeyTable[STL_DEFAULT_CLIENT_PKEY_IDX].AsReg16 = 0;
		}
	}

    IB_LOG_INFO_FMT(__func__,
           "Local node ["FMT_U64":%d] partition cap = %d, pkey = 0x%x", 
           nodeInfop->NodeGUID, sm_config.port, nodeInfop->PartitionCap, pkeyTable[0].AsReg16);
	if (!needsSet) {
        IB_LOG_INFINI_INFO0("sm pkey table already set");
		return(status);
	}

	/*
	 * Update the PKey Table of the local SM port
	 */
	for_all_pkey_tbl_blks(currPkey, currPkeyBlkNum, pkeyCap, status) {
		/* Set Attribute Modifier */
		(void)sm_get_port_pkey_table_amod(sm_config.port, currPkey, currPkeyBlkNum, pkeyCap, &amod);

		status = SM_Set_PKeyTable(fd_topology, amod, &addr,
			(STL_PARTITION_TABLE *)&pkeyTable[currPkey].AsReg16, sm_config.mkey);

		if (status != VSTATUS_OK) {
			IB_LOG_WARN_FMT(__func__,
				   "Failed to set Partition Table for local node guid "FMT_U64" port index %d",
				   nodeInfop->NodeGUID, sm_config.port);
			return(status);
		}
	}

#if defined(IB_STACK_OPENIB)
	IB_LOG_INFINI_INFO0("sm pkey table refresh");
	status = ib_refresh_devport();
	if (status != VSTATUS_OK) {
		IB_LOG_ERRORRC("cannot refresh sm pkeys rc:", status);
	}
#endif

	return(status);
}

//---------------------------------------------------------------------------//

Status_t
setPKey(uint32_t index, uint16_t pkey, int forceSweep)
{
	if(index > SM_PKEYS-1){
		return(VSTATUS_ILLPARM);
	}

	defaultPKeys[index] = pkey;

	if(forceSweep)
		sm_forceSweep("PKey Table Change");

	return(VSTATUS_OK);
}

uint16_t getPKey(uint8_t index) 
{
	if (index > SM_PKEYS - 1) {
		return 0;
	}
	return defaultPKeys[index];
}

// Verify SM knows about the pkey.
int checkPKey(uint16_t pkey)
{
	int i;

	for (i = 0; i < SM_PKEYS; ++i) {
		if (PKEY_VALUE(defaultPKeys[i]) == PKEY_VALUE(pkey)) {
			break;
		}
	}
	return (i < SM_PKEYS) ? i : -1;
}

uint16_t
smGetPortPkey(uint16_t pkey, Port_t* portp)
{
	int i;

	// Because the management pkey may occur twice in the pkey table
	// it requires special handling to avoid returning the limited
	// membership key when the full membership key is required.
	if (IB_EXPECT_FALSE(PKEY_VALUE(pkey) == STL_DEFAULT_CLIENT_PKEY)) {
		if (portp->portData->pPKey[STL_DEFAULT_FM_PKEY_IDX].AsReg16 
			== STL_DEFAULT_FM_PKEY) {
			return STL_DEFAULT_FM_PKEY;
		}
	}
	for (i = 0; i < SM_PKEYS; ++i) {
		if (PKEY_VALUE(portp->portData->pPKey[i].AsReg16) == PKEY_VALUE(pkey)) return portp->portData->pPKey[i].AsReg16;
	}
	return 0;
}

int
smCheckPortPKey(uint16_t pkey, Port_t* portp)
{
	int i;

	for (i = 0; i < SM_PKEYS; ++i) {
		if (PKEY_VALUE(portp->portData->pPKey[i].AsReg16) == PKEY_VALUE(pkey)) return 1;
	}
	return 0;
}

/*
 * Look up pkey (by value) in the endpoint's own table.  Returns 1 if present.
 * When isFull is non-NULL it is set to 1 if a matching entry is a Full
 * member, else 0.
 */
static int
smEndpointPKeyLookup(uint16_t pkey, Port_t *portp, VPort_t *vport, int *isFull)
{
	int i;
	int found = 0;
	STL_PKEY_ELEMENT *pkeys;

	if (isFull)
		*isFull = 0;

	/*
	 * CA18-17 requires a VPort's own Partition Table to govern membership.
	 * A not-yet-fetched table is therefore a failed authorization, never a
	 * fallback to the parent physical-port table.
	 */
	if (vport && !vport->pkeyValid)
		return 0;

	pkeys = sm_endpoint_pkeys(portp, vport);
	if (!pkeys)
		return 0;
	for (i = 0; i < SM_PKEYS; ++i) {
		if (PKEY_VALUE(pkeys[i].AsReg16) != PKEY_VALUE(pkey))
			continue;
		found = 1;
		if (!isFull)
			break;
		if (PKEY_TYPE(pkeys[i].AsReg16) == PKEY_TYPE_FULL) {
			*isFull = 1;
			break;
		}
	}
	return found;
}

int
smCheckEndpointPKey(uint16_t pkey, Port_t *portp, VPort_t *vport)
{
	return smEndpointPKeyLookup(pkey, portp, vport, NULL);
}

/*
 * Pairwise membership check for an explicit P_Key (IBTA 1.2 C15-0.1.21 and
 * A18.5.2.4/CA18-17): both endpoints must hold the P_Key in their own table
 * and at least one of them must be a Full member.  Two Limited members never
 * authorize each other, regardless of how their parent physical ports are
 * programmed.  An endpoint always authorizes itself.
 */
int
smCheckEndpointPairPKey(uint16_t pkey, Port_t *p1, VPort_t *v1, Port_t *p2, VPort_t *v2)
{
	int full1 = 0, full2 = 0;

	if (!smEndpointPKeyLookup(pkey, p1, v1, &full1))
		return 0;
	if (sm_same_endpoint(p1, v1, p2, v2))
		return 1;
	if (!smEndpointPKeyLookup(pkey, p2, v2, &full2))
		return 0;
	return full1 || full2;
}

/*
 * Per-VF membership of an endpoint.  A physical endpoint uses the VF
 * membership bitsets computed by the SM.  A VPort must additionally hold the
 * VF's P_Key in its own Partition Table (CA18-17); its parent's membership is
 * necessary but never sufficient, and a VPort's Full/Limited status comes
 * from its own table entry, not from the parent's fullPKeyMember bit.
 */
static int
smEndpointVfMember(Port_t *portp, VPort_t *vport, VirtualFabrics_t *vfs, int vf)
{
	if (!bitset_test(&portp->portData->vfMember, vf))
		return 0;
	if (!vport) {
		/* Bits a named VPort added to its parent do not make the PF a member. */
		return !bitset_test(&portp->portData->vportOnlyVfMember, vf);
	}
	return smEndpointPKeyLookup(vfs->v_fabric_all[vf].pkey, portp, vport, NULL);
}

static int
smEndpointVfFull(Port_t *portp, VPort_t *vport, VirtualFabrics_t *vfs, int vf)
{
	int full = 0;

	if (!vport) {
		if (bitset_test(&portp->portData->vportOnlyFullMember, vf))
			return 0;
		return bitset_test(&portp->portData->fullPKeyMember, vf);
	}
	if (!bitset_test(&portp->portData->vfMember, vf))
		return 0;
	(void)smEndpointPKeyLookup(vfs->v_fabric_all[vf].pkey, portp, vport, &full);
	return full;
}

int
smValidatePortPKey(uint16_t pkey, Port_t* portp)
{
	int i;

	for (i = 0; i < SM_PKEYS; ++i) {
		if ((PKEY_VALUE(portp->portData->pPKey[i].AsReg16) == PKEY_VALUE(pkey)) &&
			((PKEY_TYPE(pkey) == PKEY_TYPE_FULL) ||
			 (PKEY_TYPE(portp->portData->pPKey[i].AsReg16) == PKEY_TYPE_FULL))) {
			return 1;
		}
	}
	return 0;
}

int
smValidateEndpointPKey(uint16_t pkey, Port_t *portp, VPort_t *vport)
{
	int i;
	STL_PKEY_ELEMENT *pkeys;

	/* See smCheckEndpointPKey(): missing VPort state must fail closed. */
	if (vport && !vport->pkeyValid)
		return 0;

	pkeys = sm_endpoint_pkeys(portp, vport);
	if (!pkeys)
		return 0;
	for (i = 0; i < SM_PKEYS; ++i) {
		if ((PKEY_VALUE(pkeys[i].AsReg16) == PKEY_VALUE(pkey)) &&
			((PKEY_TYPE(pkey) == PKEY_TYPE_FULL) ||
			 (PKEY_TYPE(pkeys[i].AsReg16) == PKEY_TYPE_FULL))) {
			return 1;
		}
	}
	return 0;
}

int
smValidateGsiMadPKey(Mai_t *maip, uint8_t mgmntAllowedRequired, uint8_t antiSpoof)
{ 
#if 1
    /*
     * WORKAROUND: PM pm_async_rcv: error on mai_recv for PM async receive rc: 1: Bad status
     *
     * This is a temporary workaround to ignore the invalid management PKEY in the
     * response packets of GSI related FM components (i.e., PM, SA, PA, and
     * FE), until the bug is fixed in the JKR Host Driver.
     */
    return 1;
#else

    int valid = 0; 
    Node_t *pNode; 
    Port_t *pPort; 

    // Anti-spoof checking disabled; just check the pkey in the mad packet for management allowed.
    if (antiSpoof == 0) {
        if (mgmntAllowedRequired) {
            if (maip->addrInfo.pkey==STL_DEFAULT_FM_PKEY)
                valid = 1;    // validate PKEY for full member
        } else {
            if ((maip->addrInfo.pkey==STL_DEFAULT_FM_PKEY) || 
                (maip->addrInfo.pkey==STL_DEFAULT_CLIENT_PKEY))
                valid = 1;    
        }

        return valid;
    }


    // Antispoof is enabled...check the pkey as well as lookup the pkeys in the SM database
    // to make sure no one is lying about their pkey.
    (void)vs_rdlock(&old_topology_lock); 
    
    if ((pPort = sm_find_node_and_port_lid(&old_topology, maip->addrInfo.slid, &pNode)) != NULL) {
        if (sm_valid_port(pPort) && pPort->state > IB_PORT_DOWN) {
            if (mgmntAllowedRequired) {
                if (maip->addrInfo.pkey == STL_DEFAULT_FM_PKEY)
                    valid = sm_valid_port_mgmt_allowed_pkey(pPort);    // validate PKEY for full member
            } else {
                if (pNode->nodeInfo.NodeType == NI_TYPE_CA) {
                    if (maip->addrInfo.pkey == STL_DEFAULT_FM_PKEY)
                        valid = sm_valid_port_mgmt_allowed_pkey(pPort);    // validate PKEY for full member HFI
                    else if (maip->addrInfo.pkey == STL_DEFAULT_CLIENT_PKEY) {
                        // validate PKEY for limited member HFI
                        if (PKEY_VALUE(pPort->portData->pPKey[STL_DEFAULT_CLIENT_PKEY_IDX].AsReg16) == PKEY_VALUE(STL_DEFAULT_CLIENT_PKEY))
                            valid = 1; 
                    }
                } else if (pNode->nodeInfo.NodeType == NI_TYPE_SWITCH) {
                    // Only switch port 0 should be assigned a lid.
                    if (pPort->index == 0) {
                        if (pNode->switchInfo.u2.s.EnhancedPort0) {
                            // Enhanced Port 0 can use either limited or full pkey.
                            if (maip->addrInfo.pkey == STL_DEFAULT_FM_PKEY) {
                                    valid = sm_valid_port_mgmt_allowed_pkey(pPort);    // validate PKEY for full member on ESP0
                            } else if (maip->addrInfo.pkey == STL_DEFAULT_CLIENT_PKEY) {
                                if (PKEY_VALUE(pPort->portData->pPKey[STL_DEFAULT_CLIENT_PKEY_IDX].AsReg16) == PKEY_VALUE(STL_DEFAULT_CLIENT_PKEY))
                                    valid = 1; 
                            }
                        // Base port 0 must _only_ use full pkey.
                        } else if (maip->addrInfo.pkey == STL_DEFAULT_FM_PKEY)
							valid = sm_valid_port_mgmt_allowed_pkey(pPort);
                    } 
                }
            }
        } 
    }
    
    (void)vs_rwunlock(&old_topology_lock);
    
    return valid;
#endif	/* WORKAROUND */
}

int
smValidatePortPKey2Way(uint16_t pkey, Port_t* port1p, Port_t* port2p)
{
	int i, j;

	if (port1p == port2p) return 1;

	// Special handling required for management pkey.
	if (IB_EXPECT_FALSE(PKEY_VALUE(pkey) == STL_DEFAULT_CLIENT_PKEY)) {
		// A special case may exist where the FM PKEY is actually in index 1 instead of 2.
		if (port1p->portData->pPKey[STL_DEFAULT_FM_PKEY_IDX].AsReg16 == STL_DEFAULT_FM_PKEY ||
			port1p->portData->pPKey[STL_DEFAULT_CLIENT_PKEY_IDX].AsReg16 == STL_DEFAULT_FM_PKEY)
			return smValidatePortPKey(STL_DEFAULT_FM_PKEY, port2p);
		else
			return smValidatePortPKey(STL_DEFAULT_CLIENT_PKEY, port2p);
	}

	for (i=0; i<SM_PKEYS; ++i) {
		if (PKEY_VALUE(port1p->portData->pPKey[i].AsReg16) == PKEY_VALUE(pkey)) {
			for (j=0; j<SM_PKEYS; ++j) {
				if (PKEY_VALUE(port2p->portData->pPKey[j].AsReg16) == PKEY_VALUE(pkey)) {
					if ((PKEY_TYPE(port1p->portData->pPKey[i].AsReg16) == PKEY_TYPE_FULL) ||
						(PKEY_TYPE(port2p->portData->pPKey[j].AsReg16) == PKEY_TYPE_FULL)) {
						return 1;
					}
					return 0;
				}
			}
			return 0;
		}
	}
	return 0;
}

uint16_t
smGetRequestPkeyIndex(uint8_t pkeyIndex,  STL_LID slid) {
	Port_t*		reqPortp;
	Port_t*		smPortp;
	uint16_t	pkey;
	
	if (pkeyIndex > SM_PKEYS-1) return INVALID_PKEY;

	reqPortp = sm_find_active_port_lid(&old_topology, slid);
	if (sm_valid_port(reqPortp) && (reqPortp->state > IB_PORT_DOWN)) {
		pkey = reqPortp->portData->pPKey[pkeyIndex].AsReg16;
		smPortp = sm_get_port(old_topology.node_head, sm_config.port);
		if (smValidatePortPKey2Way(pkey, reqPortp, smPortp)) {
			return pkey;
		}
	} 
	return INVALID_PKEY;
}

uint16_t
smGetCommonPKey(Port_t* port1, Port_t* port2) {

	uint16_t	pkey;
	uint8_t		pkeyEntry;
	int			defPkeyEntry=-1;

	for (pkeyEntry=0; pkeyEntry<SM_PKEYS; pkeyEntry++) {
		pkey = port1->portData->pPKey[pkeyEntry].AsReg16;

		if (PKEY_VALUE(pkey) == INVALID_PKEY) break;
	
		if (PKEY_VALUE(pkey) == PKEY_VALUE(STL_DEFAULT_FM_PKEY)) { 
			if (defPkeyEntry < 0 || PKEY_TYPE(pkey) == PKEY_TYPE_FULL)
				defPkeyEntry = pkeyEntry;
			continue;
		}

		if (smValidatePortPKey(pkey, port2)) return PKEY_VALUE(pkey);
	}

	// use default if defined
	if ((defPkeyEntry >= 0) &&
		smValidatePortPKey(port1->portData->pPKey[defPkeyEntry].AsReg16, port2)) {
		return PKEY_VALUE(port1->portData->pPKey[defPkeyEntry].AsReg16);
	}
	return INVALID_PKEY;
}

uint16_t getDefaultPKey(void)
{
	return defaultPKeys[STL_DEFAULT_FM_PKEY_IDX];
}


// is Service ID explicitly in VF
// does not cover unmatchedServiceId option
bool_t
smCheckServiceId(int vf, uint64_t serviceId, VirtualFabrics_t *VirtualFabrics)
{
    cl_map_item_t   *cl_map_item;
	VFAppSid_t	*app;

    for (cl_map_item = cl_qmap_head(&VirtualFabrics->v_fabric_all[vf].apps.sidMap);
        cl_map_item != cl_qmap_end(&VirtualFabrics->v_fabric_all[vf].apps.sidMap);
        cl_map_item = cl_qmap_next(cl_map_item)) {
        app = XML_QMAP_VOID_CAST cl_qmap_key(cl_map_item);
		if ((!app->service_id_last &&
		 	(serviceId == app->service_id)) ||
			((app->service_id <= serviceId) &&
	     	(app->service_id_last >= serviceId)) ||
	    	((serviceId & app->service_id_mask) == 
		 	(app->service_id & app->service_id_mask))) {

			return TRUE;
		}
	}
	return FALSE;
}

// validate serviceId for VF.  Also covers the unmatchedSid option
Status_t
smVFValidateVfServiceId(int vf, uint64_t serviceId)
{
	int vf2;
	VirtualFabrics_t *VirtualFabrics = old_topology.vfs_ptr;

	if (vf >= VirtualFabrics->number_of_vfs_all) return VSTATUS_BAD;

	// Check for service ID	
	if (smCheckServiceId(vf, serviceId, VirtualFabrics))
		return VSTATUS_OK;

	if (!VirtualFabrics->v_fabric_all[vf].apps.select_unmatched_sid)
		return VSTATUS_BAD;

	for (vf2 = 0; vf2 < VirtualFabrics->number_of_vfs_all && vf2 < MAX_VFABRICS; vf2++) {
		if (smCheckServiceId(vf2, serviceId, VirtualFabrics))
			// app found in another VF
			return VSTATUS_BAD;
	}
	return VSTATUS_OK;
}

// called in outer loop of path record query.  return a bitmask of VFs to be processed
// It should filter down those VFs based on pkey, SL, mtu and rate.
//
// Then main loop of PathRecord query would look like:
// for all srcport/dstport pairs to consider
//     call this function to filter down to a list of VFs (via a bitmask)
//     for each VF in bitmask
//         routing.select_path_lids(....,vf)
//             [lids returned could be controlled by vf.SecondaryRouteOnly]

// srcVp/dstVp are the VPort endpoints (or NULL for the physical port itself).
// For a VPort endpoint, VF membership and Full/Limited status are taken from
// that VPort's own Partition Table (CA18-17), never from its parent port.
Status_t
smGetValidatedVFs(Port_t* srcport, VPort_t* srcVp, Port_t* dstport, VPort_t* dstVp,
					uint16_t pkey, uint8_t reqSL, uint8_t respSL,
					uint64_t serviceId, uint8_t checkServiceId, bitset_t* vfs) {
	int			vf;
	uint8_t		appFound=0;
	uint8_t		srvIdInVF=0;
	VirtualFabrics_t *VirtualFabrics = old_topology.vfs_ptr;

	for (vf = 0; vf < VirtualFabrics->number_of_vfs_all && vf < MAX_VFABRICS; vf++) {
		if (VirtualFabrics->v_fabric_all[vf].standby) continue;
		if (checkServiceId) {
			srvIdInVF = 0;
			// Check for service ID
			if (smCheckServiceId(vf, serviceId, VirtualFabrics)) {
				srvIdInVF = 1;
				if (!appFound) {
					// found actual match, clear any unmatched sid vfs
					bitset_clear_all(vfs);
					appFound=1;
				}
			}

			if (appFound && !srvIdInVF) continue;

			if (!appFound && !VirtualFabrics->v_fabric_all[vf].apps.select_unmatched_sid) continue;
		}

		// Is this the proper vf?
		if ((pkey != 0) && (PKEY_VALUE(pkey) != PKEY_VALUE(VirtualFabrics->v_fabric_all[vf].pkey))) continue;

		// Are these the proper sls?
		uint32_t qos_idx = VirtualFabrics->v_fabric_all[vf].qos_index;
		if ((reqSL < STL_MAX_SLS) && (reqSL != VirtualFabrics->qos_all[qos_idx].base_sl)) continue;
		if ((respSL < STL_MAX_SLS) && (respSL != VirtualFabrics->qos_all[qos_idx].resp_sl)) continue;

		if (sm_config.enforceVFPathRecs) {
			// One is full?
			if (!sm_same_endpoint(srcport, srcVp, dstport, dstVp) &&
				!smEndpointVfFull(srcport, srcVp, VirtualFabrics, vf) &&
				!smEndpointVfFull(dstport, dstVp, VirtualFabrics, vf)) continue;

			// Are both src and dst part of this VF?
			if (!smEndpointVfMember(srcport, srcVp, VirtualFabrics, vf)) continue;
			if (!smEndpointVfMember(dstport, dstVp, VirtualFabrics, vf)) continue;

			bitset_set(vfs, vf);
		}
		else {

			// If we are not checking that the src/dst ports are in the same VF,
			// then need to check that pkey shared between the source and destination ports
			int	vf2;
			Port_t*  tstport = 0;
			VPort_t* tstVp = NULL;
			if (sm_same_endpoint(srcport, srcVp, dstport, dstVp)) { tstport = dstport; tstVp = dstVp; }
			else if (smEndpointVfFull(srcport, srcVp, VirtualFabrics, vf)) { tstport = dstport; tstVp = dstVp; }
			else if (smEndpointVfFull(dstport, dstVp, VirtualFabrics, vf)) { tstport = srcport; tstVp = srcVp; }

			if (tstport == 0) continue; // Case where neither port is a full member of this VF

			uint16_t tstpkey = VirtualFabrics->v_fabric_all[vf].pkey;

			for (vf2 = 0; vf2 < VirtualFabrics->number_of_vfs_all && vf2 < MAX_VFABRICS; vf2++) {
				if (VirtualFabrics->v_fabric_all[vf2].standby) continue;
				if (checkServiceId) {
					// Check for service ID
					if (smCheckServiceId(vf2, serviceId, VirtualFabrics)) {
						if (!appFound) {
							// Outer loop is using unmatched, exit this loop because this vf will be found later in outer loop.
							break;
						}
					} else if (appFound || !VirtualFabrics->v_fabric_all[vf2].apps.select_unmatched_sid) {
						// Two cases to skip:
						//    App is found and no service ID match on this vf, continue to next vf.
						//    Unmatched is in use and this vf is not using unmatched.
						continue;
					}
				}

				// To have a path between VFs, the VFs must share the same PKEY and Base SL
				// (AND Response SL if either VF requires Response SLs).
				// Only need to check base SL b/c rules for SL sharing requires consistent pairing among VFs
				if (PKEY_VALUE(tstpkey) != PKEY_VALUE(VirtualFabrics->v_fabric_all[vf2].pkey)) continue;
				uint32_t qos_idx2 = VirtualFabrics->v_fabric_all[vf2].qos_index;
				if (qos_idx != qos_idx2) continue;

				if (smEndpointVfMember(tstport, tstVp, VirtualFabrics, vf2)) {
					bitset_set(vfs, vf2);
				}
			}
		}
	}

	return VSTATUS_OK;
}

int mgidMatch(uint64_t mgid[2], VFAppMgid_t * app) {

	if (app->mgid_last[0] != 0 || app->mgid_last[1] != 0) {
		if (mgid[0] < app->mgid[0]) return 0;

		if ((mgid[0] == app->mgid[0]) &&
			(mgid[1] < app->mgid[1])) return 0;


		if (mgid[0] > app->mgid_last[0]) return 0;

		if ((mgid[0] == app->mgid_last[0]) &&
			(mgid[1] > app->mgid_last[1])) return 0;

		return 1;

	} else if (((mgid[0] & app->mgid_mask[0]) == app->mgid[0]) &&
		   	   ((mgid[1] & app->mgid_mask[1]) == app->mgid[1])) {
		return  1;
	}

	return 0;
}

// is MGID explicitly in VF
// does not cover unmatchedMGid option
static bool_t
smCheckMGid(VF_t* vfp, uint64_t mGid[2])
{
    cl_map_item_t   *cl_map_item;
	VFAppMgid_t 	*app;

	for_all_qmap_ptr(&vfp->apps.mgidMap, cl_map_item, app) {
		if (mgidMatch(mGid, app)) {
			return TRUE;
		}
	}
	return FALSE;
}

// validate mGid for VF.  Also covers the unmatchedMGid option
Status_t
smVFValidateVfMGid(VirtualFabrics_t *VirtualFabrics, int vf, uint64_t mGid[2])
{
	int vf2;

	if (vf >= MAX_VFABRICS) return VSTATUS_BAD;

	// Check for MGID	
	if (smCheckMGid(&VirtualFabrics->v_fabric_all[vf], mGid))
		return VSTATUS_OK;

	if (!VirtualFabrics->v_fabric_all[vf].apps.select_unmatched_mgid)
		return VSTATUS_BAD;

	for (vf2 = 0; vf2 < VirtualFabrics->number_of_vfs_all && vf2 < MAX_VFABRICS; vf2++) {
		if (smCheckMGid(&VirtualFabrics->v_fabric_all[vf2], mGid))
			// mgid found in another VF
			return VSTATUS_BAD;
	}
	return VSTATUS_OK;
}

//
// This function is called from sa_McMemberRecord_Set. It essentially
// validates a McGroup Create request against the VF config in the SM by
// trying to find a VF that matches both the parameters in the McMember
// Record and to which the joiner port belongs. If a requestor port is
// specified, also verify that the requestor is a member of that VF.
//
// If a matching VF is found, search through the applications that might
// match the supplied MGid in the McMember record.
//
// Returns VSTATUS_OK if a matching VF is found.
//
// TODO: When multi-subnet support eventually gets implemented, we
// should think about how the VF concepts extend across subnets. This
// affects the flowLabel, tClass, hopLimit, and scope parameters in the
// request, and as such careful consideration needs to be paid to
// implementing matching rules for these parameters as well. This is the
// main reason that this function gets passed the entire McMember record,
// rather than a subset of the parameters.
//
Status_t
smVFValidateMcGrpCreateParams(Port_t * joiner, VPort_t * joinVp,
                              Port_t * requestor, VPort_t * reqVp,
                              STL_MCMEMBER_RECORD * mcMemberRec, bitset_t * groupVf)
{
	VFAppMgid_t 	*app;
	Status_t		foundMatch = VSTATUS_BAD;
	bitset_t		unmatchedAll;
	int				vf;
	uint8_t			mgidFound=0;
	uint8_t			mgidInVF=0;

	uint64_t		mGid[2];
//  uint64_t		joinerGid[2];
//  uint64_t		requestorGid[2];
	VirtualFabrics_t *VirtualFabrics = old_topology.vfs_ptr;

	bitset_clear_all(groupVf);

	if (!VirtualFabrics || !VirtualFabrics->securityEnabled) {
		if (PKEY_VALUE(mcMemberRec->P_Key) == DEFAULT_PKEY) {
			return VSTATUS_OK;
		} else
			return VSTATUS_BAD;
	}

	// Get the MGid for the Create request
 	mGid[0] = mcMemberRec->RID.MGID.AsReg64s.H;
	mGid[1] = mcMemberRec->RID.MGID.AsReg64s.L;

	// If a requestor was supplied (as in a proxy group create request),
	// get it's port GID
	if (sm_valid_port(requestor)) {
//  	requestorGid[0] = requestor->portData->gidPrefix;
//  	requestorGid[1] = requestor->portData->guid;
	}

	// Get the GID for the port
	//
	// TODO: Loop over port's GUIDInfo Table entries instead of just the
	// port's primary Guid
	if (sm_valid_port(joiner)) {
//  	joinerGid[0] = joiner->portData->gidPrefix;
//  	joinerGid[1] = joiner->portData->guid;

	} else {
		return VSTATUS_BAD;
	}

	bitset_init(&sm_pool, &unmatchedAll, MAX_VFABRICS);

	// Loop over virtual fabrics
	for (vf = 0; vf < VirtualFabrics->number_of_vfs_all; vf++) {
		cl_map_item_t   *it;
		VF_t *vfp = &VirtualFabrics->v_fabric_all[vf];

		if (VirtualFabrics->v_fabric_all[vf].standby) continue;

		// Continue if virtual fabric parameters don't match those in the mcMemberRecord.
		mgidInVF = 0;

		for (it = cl_qmap_head(&vfp->apps.mgidMap);
			it != cl_qmap_end(&vfp->apps.mgidMap);
			it = cl_qmap_next(it)) {
			app = XML_QMAP_VOID_CAST cl_qmap_key(it);

			//printf("Request MGID: "FMT_GID"\n\tApp.mgid: "FMT_GID
			//        "\n\tApp.mgid_last: "FMT_GID"\n\tApp.mgid_mask: "FMT_GID"\n\n",
			//        mGid[0], mGid[1], app->mgid[0], app->mgid[1],
			//        app->mgid_last[0], app->mgid_last[1], app->mgid_mask[0], app->mgid_mask[1]);

			if (mgidMatch(mGid, app)) {
				mgidInVF = 1;
				mgidFound = 1;
				bitset_set(groupVf, vf);
				break;
			}

		}

		if (  // McGroup Pkey matches VF Pkey
		   (PKEY_VALUE(mcMemberRec->P_Key) != PKEY_VALUE(vfp->pkey))
		      // Check to see if the joiner/creator port is a member of this VF
		   || !smEndpointVfMember(joiner, joinVp, VirtualFabrics, vf)
		      // Check to see if the (optional) requestor port is a member of this VF
		   || (requestor != NULL && !smEndpointVfMember(requestor, reqVp, VirtualFabrics, vf))) {
			continue;
		}

		if ((VirtualFabrics->qos_all[vfp->qos_index].mcast_sl != UNDEFINED_XML8 &&
				mcMemberRec->SL != VirtualFabrics->qos_all[vfp->qos_index].mcast_sl) ||
			(VirtualFabrics->qos_all[vfp->qos_index].mcast_sl == UNDEFINED_XML8 &&
					mcMemberRec->SL != VirtualFabrics->qos_all[vfp->qos_index].base_sl))
			continue;

		if (vfp->security &&
		   !smEndpointVfFull(joiner, joinVp, VirtualFabrics, vf)) {
			// Joiner must be full member
			continue;
		}

		if (mcMemberRec->Mtu > vfp->max_mtu_int) continue;
		if (linkrate_gt(mcMemberRec->Rate, vfp->max_rate_int)) continue;

		if (mgidInVF) {
			foundMatch = VSTATUS_OK;
		}

		if (vfp->apps.select_unmatched_mgid) {
			bitset_set(&unmatchedAll, vf);
		}
	}

	if ((mgidFound == 0) && (foundMatch == VSTATUS_BAD) && unmatchedAll.nset_m) {
		foundMatch = VSTATUS_OK;
		bitset_copy(groupVf, &unmatchedAll);
	}

	bitset_free (&unmatchedAll);

	return foundMatch;
}

void
smVerifyMcastPkey(uint64_t* mGid, uint16_t pkey) {

	if (((mGid[0] & 0xffff0000) == 0) &&
		(((mGid[0] & 0xff00ffff00000000LL) == 0xff00401b00000000LL) ||
		 ((mGid[0] & 0xff00ffff00000000LL) == 0xff00601b00000000LL))) {
		mGid[0] |= ((uint64)0xffff0000 & ((uint64)MAKE_PKEY(1,pkey) << 16));
	}
}

// virtual fabric name given index
char* smGetVfName(uint16_t pKey) {
	char	*name = NULL;
	int		vf;
	VirtualFabrics_t *VirtualFabrics = old_topology.vfs_ptr;

    if (!VirtualFabrics ||
    	(VirtualFabrics->number_of_vfs_all == 0)) return NULL;

	for (vf=0; vf < VirtualFabrics->number_of_vfs_all; vf++) {
		if (VirtualFabrics->v_fabric_all[vf].standby) continue;
		if (PKEY_VALUE(pKey) == PKEY_VALUE(VirtualFabrics->v_fabric_all[vf].pkey)) {
			if (!name) {
				name = VirtualFabrics->v_fabric_all[vf].name;
			} else  {
				// Which one is it?
				return NULL;
			}
		}
	}
    return name;
}   
 
void
smGetVfMaxMtu(Port_t *portp, VPort_t *joinVp, Port_t *reqportp, VPort_t *reqVp,
	STL_MCMEMBER_RECORD *mcmp, uint8_t *maxMtu, uint8_t *maxRate) {

	int			vf;
	uint64_t	mGid[2];
	VFAppMgid_t *app;
	uint8_t		mgidFound=0;
	uint8_t		unmatchedAllMtu=0;
	uint8_t		unmatchedAllRate=0;
	VirtualFabrics_t *VirtualFabrics = old_topology.vfs_ptr;

	*maxMtu=0;
	*maxRate=0;

	if (!VirtualFabrics) {
		*maxMtu=0;
		*maxRate=0;
		return;
	}

	if (!sm_valid_port(portp)) return;
	if (!sm_valid_port(reqportp)) return;

 	mGid[0] = mcmp->RID.MGID.AsReg64s.H;
	mGid[1] = mcmp->RID.MGID.AsReg64s.L;

	for (vf=0; vf < VirtualFabrics->number_of_vfs_all; vf++) {
    	cl_map_item_t   *cl_map_item;

		if (VirtualFabrics->v_fabric_all[vf].standby) continue;

		uint32_t qos_idx = VirtualFabrics->v_fabric_all[vf].qos_index;
		if (PKEY_VALUE(mcmp->P_Key) != PKEY_VALUE(VirtualFabrics->v_fabric_all[vf].pkey)) continue;
		if (!((mcmp->SL == VirtualFabrics->qos_all[qos_idx].base_sl) ||
			(mcmp->SL == VirtualFabrics->qos_all[qos_idx].resp_sl))) continue;
		if (!smEndpointVfMember(portp, joinVp, VirtualFabrics, vf)) continue;
		if (!smEndpointVfMember(reqportp, reqVp, VirtualFabrics, vf)) continue;

		if (VirtualFabrics->v_fabric_all[vf].security &&
		    !smEndpointVfFull(portp, joinVp, VirtualFabrics, vf)) {
			// Create/joiner must be full member
			continue;
		}

    	for (cl_map_item = cl_qmap_head(&VirtualFabrics->v_fabric_all[vf].apps.mgidMap);
        	cl_map_item != cl_qmap_end(&VirtualFabrics->v_fabric_all[vf].apps.mgidMap);
        	cl_map_item = cl_qmap_next(cl_map_item)) {
        	app = XML_QMAP_VOID_CAST cl_qmap_key(cl_map_item);
			if (mgidMatch(mGid, app)) {
				mgidFound = 1;
				*maxMtu =  MAX(*maxMtu, VirtualFabrics->v_fabric_all[vf].max_mtu_int);
				if (linkrate_lt(*maxRate, VirtualFabrics->v_fabric_all[vf].max_rate_int)) {
					*maxRate = VirtualFabrics->v_fabric_all[vf].max_rate_int;
				}
				break;
			}
		}

		if (mgidFound) continue;

		if (VirtualFabrics->v_fabric_all[vf].apps.select_unmatched_mgid) {
			unmatchedAllMtu = MAX(unmatchedAllMtu, VirtualFabrics->v_fabric_all[vf].max_mtu_int);
			if (linkrate_lt(unmatchedAllRate, VirtualFabrics->v_fabric_all[vf].max_rate_int)) {
				unmatchedAllRate = VirtualFabrics->v_fabric_all[vf].max_rate_int;
			}
		}
	}

	if (!mgidFound) {
		*maxMtu = unmatchedAllMtu;
		*maxRate = unmatchedAllRate;
	}
}

void
smProcessVFNodeMembers(Node_t *nodep, int vfIdx, int qosIdx, int dgIdx, char* memberName, uint8_t isFullMember) {

	if (dgIdx != -1) {

		//loop on all ports and set vfMember
		Port_t* portp=NULL;
		PortData_t* portDataPtr=NULL;
		boolean nodeHasMembers = FALSE;
		for_all_ports(nodep,portp) {
					
			if (!sm_valid_port(portp) || portp->state <= IB_PORT_DOWN)
				continue;
			else {
				portDataPtr = portp->portData;

				if (isDgMember(dgIdx, portp->portData)) {
					//if dgMember, then set vfMember
					nodeHasMembers = TRUE;
					bitset_set(&portDataPtr->vfMember, vfIdx);
					bitset_set(&portDataPtr->qosMember, qosIdx);

					if (isFullMember) {
						bitset_set(&portDataPtr->fullPKeyMember, vfIdx);
						bitset_set(&nodep->fullPKeyMember, vfIdx);
					}
				}
			}
		}

		if (nodeHasMembers)
			bitset_set(&nodep->vfMember, vfIdx);

	}
}

void
smSetupNodeVFs(Node_t *nodep) {

	VF_t *vfp;
	int	vf;
	VirtualFabrics_t *VirtualFabrics = sm_topop->vfs_ptr;

	if (!VirtualFabrics) return;

	for (vf=0; vf < VirtualFabrics->number_of_vfs_all; vf++) {
		if (VirtualFabrics->v_fabric_all[vf].standby) continue;
		vfp = &VirtualFabrics->v_fabric_all[vf];

		//loop on all DG members that are included and set vfMember based on already acquired knowledge

		//process all full members
		int isFullMember;
		int arrayIdx;
		for (arrayIdx=0; arrayIdx<vfp->number_of_full_members; arrayIdx++) {
			isFullMember = 1;
			smProcessVFNodeMembers(nodep, vf, vfp->qos_index, vfp->full_member[arrayIdx].dg_index,
				vfp->full_member[arrayIdx].member, isFullMember);
		}

		//process all limited members
		for (arrayIdx=0; arrayIdx<vfp->number_of_limited_members; arrayIdx++) {

			if (!vfp->security) {
				// when security is off, all member are full
				isFullMember = 1;
			}
			else {
				isFullMember = 0;
			}

			smProcessVFNodeMembers(nodep, vf, vfp->qos_index, vfp->limited_member[arrayIdx].dg_index,
				vfp->limited_member[arrayIdx].member, isFullMember);
		}


	} //end loop on all VFs in VirtualFabrics*

}

boolean
smEvaluateNodeDG(Node_t* nodep, int dgIdxToEvaluate, PortRangeInfo_t* portInfo) {

	DGXmlConfig_t *dg_config = &sm_topop->vfs_ptr->dg_config;
	boolean isDgMember = FALSE;

	DGConfig_t* dgp = dg_config->dg[dgIdxToEvaluate];

	//check "Select" definition section
	if (dgp->select_all) {
		isDgMember = TRUE;
	}

	if (!isDgMember) {
		if ((dgp->select_self) && (nodep->index == 0)) {
			isDgMember = TRUE;
		}
	}

	//check "NodeType" definition section (ca, sw)
	if (!isDgMember) {
		if (((nodep->nodeInfo.NodeType == NI_TYPE_SWITCH) && (dgp->node_type_sw)) ||
			((nodep->nodeInfo.NodeType == NI_TYPE_CA) && (dgp->node_type_fi))) {
			isDgMember = TRUE;
		} 
	}

	//check "SystemImageGUID" definition section
	if (!isDgMember && (dgp->number_of_system_image_guids > 0)) {
		isDgMember = (cl_qmap_get(&dgp->system_image_guid, nodep->nodeInfo.SystemImageGUID) != 
			cl_qmap_end(&dgp->system_image_guid));
	}
	  
	//check "NodeGUID" definition section
	if (!isDgMember && (dgp->number_of_node_guids > 0)) {
		isDgMember = (cl_qmap_get(&dgp->node_guid, nodep->nodeInfo.NodeGUID) !=
			cl_qmap_end(&dgp->node_guid));
	}

	//check "NodeDesc" definition section
	if (!isDgMember) {

		boolean isFullMember = FALSE;

		if (dgp->number_of_node_descriptions > 0) {

			if (!isFullMember) {

				XmlNode_t* nodeDescPtr = dgp->node_description;
				RegExp_t* regExprPtr = dgp->reg_expr;

				while ( (nodeDescPtr != NULL)&&(regExprPtr != NULL) ) {

					if (regExprPtr->isSyntaxValid) {

						boolean isMatch = FALSE;
						RegexBracketParseInfo_t* regexInfoPtr = &regExprPtr->regexInfo;

#if defined(__VXWORKS__)
						int status = regexec(regExprPtr->regexpCompiled, sm_nodeDescString(nodep), TRUE);
						if (status)
							isMatch = TRUE;
						else
							isMatch = FALSE;
#else
						if (regexec(&regExprPtr->regexCompiled, sm_nodeDescString(nodep), MAX_BRACKETS_SUPPORTED, regExprPtr->groupArray, 0) == 0) {
							isMatch = TRUE;

							//evaluate all the bracket ranges defined
							int bracketIdx;
							for (bracketIdx=0; bracketIdx<regexInfoPtr->numBracketRangesDefined;bracketIdx++) {

								int bracketGroupNum = regexInfoPtr->bracketGroupNum[bracketIdx];

								//verify the string index of the group we are evaluating isn't -1
								if (regExprPtr->groupArray[bracketGroupNum].rm_so != (size_t)-1) {

									//Make a copy of the node name, which we will manipulate to extract the number out of using the regmatch_t struct fields
									char nodeName[strlen(sm_nodeDescString(nodep)) + 1];
									StringCopy(nodeName, sm_nodeDescString(nodep), sizeof(nodeName));
									nodeName[regExprPtr->groupArray[bracketGroupNum].rm_eo] = 0;

									//Get the number to evaluate by incrementing the node name to the position of the number
									char* numberToEval = nodeName + regExprPtr->groupArray[bracketGroupNum].rm_so;

									isMatch = isNumberInRange(numberToEval, regexInfoPtr, bracketIdx);

									if (!isMatch)
										break;
								}
								else {
									//Invalid group number for bracket evaluation
									isMatch = FALSE;
								}

							} //loop on all bracket ranges defined
						} //end if regexec matches check
#endif //if VxWorks check

							if (isMatch) {

								//set isDgMember to TRUE for all ports on this node
								isDgMember = TRUE;

								if (regexInfoPtr->portRangeDefined) {

									//set port number ranges
									int index = portInfo->numPortRanges;
									portInfo->port1[index] = regexInfoPtr->portNum1;
									portInfo->port2[index] = regexInfoPtr->portNum2;
									portInfo->numPortRanges++;
								}
								else {
									//full node match..erase previous port ranges and exit loop on all node descriptions
									regexInfoPtr->portRangeDefined = 0;
									portInfo->numPortRanges = 0;
									isFullMember = TRUE;
								}
							}

					} //end if isSyntaxValid check

					nodeDescPtr = nodeDescPtr->next;
					regExprPtr = regExprPtr->next;
				} //end while
			} // if check if full member
		} //end if num node descriptions < 0


	} //end "NodeDesc" check

	return isDgMember;
}


boolean
smEvaluatePortDG(Node_t* nodep, Port_t* portp, int dgIdxToEvaluate, bitset_t* dgMemberForPort, bitset_t* dgsEvaluated) {

	DGXmlConfig_t *dg_config = &sm_topop->vfs_ptr->dg_config;
	boolean isDgMember = FALSE;

	//Has dgIdxToEvaluate already been processed?
	if (!bitset_test(dgsEvaluated, dgIdxToEvaluate)) {

		DGConfig_t* dgp = dg_config->dg[dgIdxToEvaluate];

		//check select AllSWE0
		if (portp->index == 0) {
			if (dgp->select_swe0) {
				if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH &&
					nodep->switchInfo.u2.s.EnhancedPort0) {
					isDgMember = TRUE;
				}
			}
		}

		//check select_hfi_direct_connect
		if (!isDgMember) {
			if (dgp->select_hfi_direct_connect) {
				if (sm_hfi_direct_connect != 0 && sm_topop->num_sws == 0) { // fabric sim check
					isDgMember = TRUE;
				}
			}
		}

		//check select_all_mgmt_allowed
		if (!isDgMember) {
			if (dgp->select_all_mgmt_allowed) {
				if (portp->portData->portInfo.PortNeighborMode.MgmtAllowed) {
					isDgMember = TRUE;
				} else if (sm_stl_appliance(portp->portData->portInfo.NeighborNodeGUID)) {
					// Allow to be considered mgmt allowed if neighbor is in SM appliance
					isDgMember = TRUE;
				}
			}
		}

		//check select AllTFIs 
		if (!isDgMember) {
			if (dgp->select_all_tfis) {
				if (nodep->nodeInfo.NodeType == NI_TYPE_CA &&
					((portp->portData->capmask & PI_CM_IS_DEVICE_MGT_SUPPORTED) != 0) ) {
					isDgMember = TRUE;
				}
			}
		}


		//check "PortGUID" definition section
		if (!isDgMember && (dgp->number_of_port_guids > 0)) {
			isDgMember = (cl_qmap_get(&dgp->port_guid, portp->portData->guid) != 
				cl_qmap_end(&dgp->port_guid));
		}

		if (isDgMember)
			bitset_set(dgMemberForPort, dgIdxToEvaluate);


		//evaluate all include groups
		if (!isDgMember) {
			//Verify groupName not in includes
			if (dgp->number_of_included_groups > 0) {

				XmlIncGroup_t *group = dgp->included_group;

				while (group != NULL) {

					//find dgIdxToEvaluate for group->name
					int includedDgIdx = group->dg_index;

					//skip evaluating this group if we can't find a valid dgIdxToEvaluate
					if ( (includedDgIdx != -1) && (includedDgIdx < dg_config->number_of_dgs) ) {

						//check if we have already evaluated this includedDgIdx

						//if we have not yet evaluated, need to evaluate on its own first (includedDgIdx is also passed in as the parentDgIdx)
						if (!bitset_test(dgsEvaluated, includedDgIdx)) {
							isDgMember = smEvaluatePortDG(nodep, portp, includedDgIdx, dgMemberForPort, dgsEvaluated);

							if (isDgMember) {
								bitset_set(dgMemberForPort, dgIdxToEvaluate);
								bitset_set(dgMemberForPort, includedDgIdx);
							}

						}
						else {
							//include group already evaluated, use previous knowledge
							if (bitset_test(dgMemberForPort, includedDgIdx))
								isDgMember = TRUE;
						}

					}

					//if we find the port is a member of DG, get out of loop
					if (isDgMember)
						break;

					group = group->next;
				}
			}
		}

	}
	else { 

		//use knowledge we have already acquired to set bits for this device group
		if (bitset_test(&portp->portData->dgMember, dgIdxToEvaluate))
			isDgMember = TRUE;
	}

	//Set bit that this dgIdx has been evaluated for this port
	bitset_set(dgsEvaluated, dgIdxToEvaluate);

	return isDgMember;
}

void
smSetupNodeDGs(Node_t *nodep) {

	DGXmlConfig_t *dg_config = &sm_topop->vfs_ptr->dg_config;
	int dgIdx;
	int numGroups = dg_config->number_of_dgs;
	Node_t* oldnp = NULL;
	int reuseDGs = 0;

	//Evaluate node against node specific criteria for each defined device group
	boolean isNodeMember = FALSE;
	bitset_clear_all(&nodep->dgMembership);

	//Save port ranges for dgMembers
	int numPorts = 2;
	int dgPortRanges[numGroups][MAX_NODE_DESC_ENTRIES][numPorts];

	PortRangeInfo_t portInfo;
	int numValidPortMatches[numGroups];

	// If we've already calculated the dgMembership bitset for this node, we
	// might be able to skip re-evaluating its dgMembership again.
	if (topology_passcount > 0) {
		Port_t* portp=NULL;

		// If the description hasn't changed, we might be able to reuse
		// the existing bitset.
		oldnp = sm_find_guid(&old_topology, nodep->nodeInfo.NodeGUID);
		if (oldnp &&
			(old_topology.vfs_ptr == sm_topop->vfs_ptr) &&
			(strncmp((const char *)oldnp->nodeDesc.NodeString,
			(const char *)nodep->nodeDesc.NodeString,
			sizeof(nodep->nodeDesc.NodeString))==0)) {

			// This node is a candidate for reusing dgMembership.
			reuseDGs = 1;

			// But... we still have to check every port of the node to see if its
			// capabilitymask or the port state has changed. In either case,
			// re-evaluate.
			for_all_ports(nodep,portp) {
				Port_t* oldpp = NULL;

				if (!sm_valid_port(portp)) { continue; }

				// if the port is new for this sweep, we should re-evaluate.
				oldpp = sm_get_port(oldnp,portp->index);
				if (!sm_valid_port(oldpp)) { reuseDGs = 0; break; }

				// if the port changed states this sweep, we should re-evaluate.
				if (oldpp->state != portp->state) { reuseDGs = 0; break; }

				// if the port changed capabilities, we should re-evaluate.
				if (oldpp->portData->capmask != portp->portData->capmask){ reuseDGs = 0; break; }
				if (oldpp->portData->capmask2 != portp->portData->capmask2){ reuseDGs = 0; break; }
				if (oldpp->portData->capmask3 != portp->portData->capmask3){ reuseDGs = 0; break; }
			}

			if (reuseDGs) {
				bitset_copy(&nodep->dgMembership, &oldnp->dgMembership);
			}
		}
	}

	// For each node, evaluate the membership of that node.
	memset(numValidPortMatches, 0, sizeof(int)*numGroups);
	if (!reuseDGs) for (dgIdx = 0; dgIdx < numGroups; dgIdx++) {

		//clear num port ranges defined
		portInfo.numPortRanges = 0;

		// This may alter portInfo.numPortRanges.
		isNodeMember = smEvaluateNodeDG(nodep, dgIdx, &portInfo);

		if (isNodeMember) {
			bitset_set(&nodep->dgMembership, dgIdx);

			//reset number port matches
			numValidPortMatches[dgIdx] = 0;

			//Save all port ranges
			int portIdx;
			for (portIdx = 0; portIdx < portInfo.numPortRanges; portIdx++) {
				int validPortIdx = numValidPortMatches[dgIdx];
				dgPortRanges[dgIdx][validPortIdx][0] = portInfo.port1[portIdx];
				dgPortRanges[dgIdx][validPortIdx][1] = portInfo.port2[portIdx];
				numValidPortMatches[dgIdx]++;
			}
		}

	}

	//Evaluate port specific criteria (including evaluating include groups of each device group)
	Port_t* portp=NULL;
	Port_t* oldpp=NULL;
	for_all_ports(nodep,portp) {

		if (!sm_valid_port(portp) || portp->state <= IB_PORT_DOWN) {
			// Skip over inactive ports.
			continue;
		}

		if (reuseDGs) {
			// We can copy this from the old topology.
			oldpp = sm_get_port(oldnp, portp->index);
			if (sm_valid_port(oldpp)) {
				bitset_copy(&portp->portData->dgMember, &oldpp->portData->dgMember);
				// Skip further evaluation.
				continue;
			}
		}

		// We couldn't copy from the old topo, so do the work from scratch.

		//create bitset to track which DGs we've evaluated for this node
		bitset_t dgsEvaluated;
		bitset_init(&sm_pool, &dgsEvaluated, numGroups);

		// loop on all device groups to determine which groups this port is a member of.
		for (dgIdx = 0; dgIdx < numGroups; dgIdx++) {
			bool_t isMember = FALSE;
			// Check if Node is a Member
			if (bitset_test(&nodep->dgMembership, dgIdx)) {
				// If port range was specified, check if evaluated port is within range
				if (numValidPortMatches[dgIdx] > 0) {
					//loop on each defined port range
					int portIdx;
					for (portIdx = 0; portIdx < numValidPortMatches[dgIdx]; portIdx++) {
						//verify port index is within the range defined
						if ( (portp->index >= dgPortRanges[dgIdx][portIdx][0]) && (portp->index <= dgPortRanges[dgIdx][portIdx][1]) ) {
							isMember = TRUE;
							bitset_set(&dgsEvaluated, dgIdx);
						}
					}
				} else {
					// If port was not specified, assume all ports on node
					isMember = TRUE;
					bitset_set(&dgsEvaluated, dgIdx);
				}
			}
			// if port did not inherit membership from node, then evaluate port level details
			if (!isMember)
				isMember = smEvaluatePortDG(nodep, portp, dgIdx, &portp->portData->dgMember, &dgsEvaluated);

			if (isMember) {
				bitset_set(&portp->portData->dgMember, dgIdx);
			}
		}
		bitset_free(&dgsEvaluated);
	}
}

/*
 * TRUE if DeviceGroup dgIdx (or a group it includes) names the VPort by
 * PortGUID, or by VNode NodeGUID when that differs from the physical HFI's.
 * Selects/NodeType/NodeDesc criteria describe the physical node and are not
 * applied to VPorts.  depth bounds the include walk.
 */
static boolean
_dg_names_vport(DGXmlConfig_t *dgc, int dgIdx, const VPort_t *vport,
	uint64_t physNodeGuid, uint32_t depth)
{
	DGConfig_t *dgp;
	XmlIncGroup_t *group;

	if (dgIdx < 0 || dgIdx >= (int)dgc->number_of_dgs || depth > dgc->number_of_dgs)
		return FALSE;
	dgp = dgc->dg[dgIdx];
	if (dgp->number_of_port_guids &&
		cl_qmap_get(&dgp->port_guid, vport->vnodeInfo.PortGUID) != cl_qmap_end(&dgp->port_guid))
		return TRUE;
	if (dgp->number_of_node_guids && vport->nodeGUID != physNodeGuid &&
		cl_qmap_get(&dgp->node_guid, vport->nodeGUID) != cl_qmap_end(&dgp->node_guid))
		return TRUE;
	for (group = dgp->included_group; group; group = group->next) {
		if (_dg_names_vport(dgc, group->dg_index, vport, physNodeGuid, depth + 1))
			return TRUE;
	}
	return FALSE;
}

/* TRUE if DeviceGroup dgIdx selects every HFI (Select All or NodeType FI). */
static boolean
_dg_selects_all_hfis(DGXmlConfig_t *dgc, int dgIdx, uint32_t depth)
{
	DGConfig_t *dgp;
	XmlIncGroup_t *group;

	if (dgIdx < 0 || dgIdx >= (int)dgc->number_of_dgs || depth > dgc->number_of_dgs)
		return FALSE;
	dgp = dgc->dg[dgIdx];
	if (dgp->select_all || dgp->node_type_fi)
		return TRUE;
	for (group = dgp->included_group; group; group = group->next) {
		if (_dg_selects_all_hfis(dgc, group->dg_index, depth + 1))
			return TRUE;
	}
	return FALSE;
}

static boolean
_vport_bitset_alloc(bitset_t *bs)
{
	if (bs->bits_m)
		return TRUE;
	return bitset_init(&sm_pool, bs, MAX_VFABRICS) ? TRUE : FALSE;
}

/*
 * Membership of one VPort (index > 0) that a vFabric DeviceGroup names.
 * vport->vfMember gets the named vFabrics plus the parent's own All-member
 * vFabrics; the parent port gets the named ones too (tracked in
 * vportOnlyVfMember/vportOnlyFullMember) so its table and its neighbor
 * switch port's enforcement table carry the P_Key.  A VPort never raises
 * its parent to Full management membership.
 */
static void
_vport_setup_vfs(Node_t *nodep, Port_t *portp, VPort_t *vport,
	VirtualFabrics_t *vfs, bitset_t *allMemberVfs)
{
	PortData_t *pd = portp->portData;
	DGXmlConfig_t *dgc = &vfs->dg_config;
	uint32_t vf, i;

	for (vf = 0; vf < vfs->number_of_vfs_all && vf < MAX_VFABRICS; ++vf) {
		VF_t *vfp = &vfs->v_fabric_all[vf];
		boolean named = FALSE, full = FALSE;

		if (vfp->standby)
			continue;
		for (i = 0; i < vfp->number_of_full_members; ++i) {
			if (_dg_names_vport(dgc, vfp->full_member[i].dg_index, vport,
				nodep->nodeInfo.NodeGUID, 0)) {
				named = full = TRUE;
				break;
			}
		}
		for (i = 0; !full && i < vfp->number_of_limited_members; ++i) {
			if (_dg_names_vport(dgc, vfp->limited_member[i].dg_index, vport,
				nodep->nodeInfo.NodeGUID, 0)) {
				named = TRUE;
				full = !vfp->security;
				break;
			}
		}
		if (!named)
			continue;

		if (!vport->vfExplicit) {
			if (!_vport_bitset_alloc(&vport->vfMember) ||
				!_vport_bitset_alloc(&vport->fullPKeyMember)) {
				IB_LOG_ERROR_FMT(__func__,
					"Out of memory; VPort "FMT_U64" vFabric membership not applied",
					vport->vnodeInfo.PortGUID);
				bitset_free(&vport->vfMember);
				bitset_free(&vport->fullPKeyMember);
				return;
			}
			vport->vfExplicit = 1;
		}
		bitset_set(&vport->vfMember, vf);
		if (full)
			bitset_set(&vport->fullPKeyMember, vf);

		if (!bitset_test(&pd->vfMember, vf)) {
			if (!_vport_bitset_alloc(&pd->vportOnlyVfMember)) {
				IB_LOG_ERROR_FMT(__func__,
					"Out of memory; VPort "FMT_U64" vFabric %s not added to parent port",
					vport->vnodeInfo.PortGUID, vfp->name);
				continue;
			}
			bitset_set(&pd->vportOnlyVfMember, vf);
			bitset_set(&pd->vfMember, vf);
			bitset_set(&pd->qosMember, vfp->qos_index);
			bitset_set(&nodep->vfMember, vf);
		}
		if (full && PKEY_VALUE(vfp->pkey) != DEFAULT_PKEY &&
			!bitset_test(&pd->fullPKeyMember, vf) &&
			_vport_bitset_alloc(&pd->vportOnlyFullMember)) {
			bitset_set(&pd->vportOnlyFullMember, vf);
			bitset_set(&pd->fullPKeyMember, vf);
			bitset_set(&nodep->fullPKeyMember, vf);
		}
	}

	if (!vport->vfExplicit)
		return;

	for (vf = 0; (vf = bitset_find_next_one(allMemberVfs, vf)) != (uint32_t)-1; ++vf) {
		if (!bitset_test(&pd->vfMember, vf) || bitset_test(&pd->vportOnlyVfMember, vf) ||
			bitset_test(&vport->vfMember, vf))
			continue;
		bitset_set(&vport->vfMember, vf);
		if (bitset_test(&pd->fullPKeyMember, vf) && !bitset_test(&pd->vportOnlyFullMember, vf))
			bitset_set(&vport->fullPKeyMember, vf);
	}

	IB_LOG_VERBOSE_FMT(__func__,
		"%s port %u VPort %u GUID "FMT_U64" named in vFabric DeviceGroups (%u vFabrics)",
		sm_nodeDescString(nodep), portp->index, vport->vportIndex,
		vport->vnodeInfo.PortGUID, (unsigned int)bitset_nset(&vport->vfMember));
}

/*
 * Evaluate vFabric membership of VPorts named by DeviceGroups.  Runs once per
 * sweep after discovery (physical DG/VF membership) and before any Partition
 * Table is computed.  No-op unless SR-IOV is enabled and VPorts exist.
 */
void
smSetupVPortVFs(Topology_t *topop)
{
	VirtualFabrics_t *vfs = topop->vfs_ptr;
	bitset_t allMemberVfs;
	Node_t *nodep;
	Port_t *portp;
	uint32_t vf, i;

	if (!sm_config.sriov_enabled || !vfs)
		return;
	if (!bitset_init(&sm_pool, &allMemberVfs, MAX_VFABRICS)) {
		IB_LOG_ERROR0("can't allocate VPort vFabric bitset");
		return;
	}

	for (vf = 0; vf < vfs->number_of_vfs_all && vf < MAX_VFABRICS; ++vf) {
		VF_t *vfp = &vfs->v_fabric_all[vf];

		if (vfp->standby)
			continue;
		for (i = 0; i < vfp->number_of_full_members; ++i) {
			if (_dg_selects_all_hfis(&vfs->dg_config, vfp->full_member[i].dg_index, 0))
				bitset_set(&allMemberVfs, vf);
		}
		for (i = 0; i < vfp->number_of_limited_members; ++i) {
			if (_dg_selects_all_hfis(&vfs->dg_config, vfp->limited_member[i].dg_index, 0))
				bitset_set(&allMemberVfs, vf);
		}
	}

	for_all_nodes(topop, nodep) {
		if (nodep->nodeInfo.NodeType != NI_TYPE_CA)
			continue;
		for_all_physical_ports(nodep, portp) {
			PortData_t *pd;
			uint32_t v;

			if (!sm_valid_port(portp) || portp->state <= IB_PORT_DOWN)
				continue;
			pd = portp->portData;
			if (!pd->virtualizationEnabled || !pd->vports)
				continue;
			/* VPort0 is the physical port identity; DGs already matched it. */
			for (v = 1; v < pd->numVPorts; ++v) {
				if (pd->vports[v].guidValid)
					_vport_setup_vfs(nodep, portp, &pd->vports[v], vfs, &allMemberVfs);
			}
		}
	}

	bitset_free(&allMemberVfs);
}

/*
 * VPort table entry for one parent table entry, or 0 to leave it out.
 * Management P_Keys are taken from the parent as is.
 */
static uint16_t
_vport_pkey_entry(PortData_t *pd, VPort_t *vport, VirtualFabrics_t *vfs, uint16_t parentEntry)
{
	uint16_t pk = PKEY_VALUE(parentEntry);
	boolean mapped = FALSE, member = FALSE, full = FALSE;
	uint32_t vf;

	if (!parentEntry || pk == DEFAULT_PKEY)
		return parentEntry;

	for (vf = 0; vf < vfs->number_of_vfs_all && vf < MAX_VFABRICS; ++vf) {
		VF_t *vfp = &vfs->v_fabric_all[vf];

		if (vfp->standby || PKEY_VALUE(vfp->pkey) != pk || !bitset_test(&pd->vfMember, vf))
			continue;
		mapped = TRUE;
		if (vport->vfExplicit) {
			if (!bitset_test(&vport->vfMember, vf))
				continue;
			member = TRUE;
			full |= bitset_test(&vport->fullPKeyMember, vf) || PKEY_TYPE(vfp->pkey);
		} else {
			if (bitset_test(&pd->vportOnlyVfMember, vf))
				continue;
			member = TRUE;
			full |= (bitset_test(&pd->fullPKeyMember, vf) &&
				!bitset_test(&pd->vportOnlyFullMember, vf)) || PKEY_TYPE(vfp->pkey);
		}
	}

	if (!mapped)
		return vport->vfExplicit ? 0 : parentEntry;
	if (!member)
		return 0;
	return pk | (full ? FULL_MEMBER : 0);
}

/*
 * Build a VPort's Partition Table (out[0..outLen-1], outLen a whole number of
 * blocks) from its parent physical port's computed table.
 *  - A VPort no DeviceGroup names mirrors the parent, minus P_Keys the parent
 *    holds only for a named sibling VPort.  With no named VPorts on the port
 *    this is the plain block mirror the SM has always programmed.
 *  - A named VPort gets the parent's management P_Keys plus vport->vfMember
 *    (see _vport_setup_vfs()), Full/Limited per its own membership.
 * Entries keep the parent's index when below VNodeInfo.PartitionCap; the
 * rest are packed into free non-management slots.  Returns the number of
 * P_Keys left out for lack of room (here or on the parent).
 */
int
sm_compute_vport_pkeys(Port_t *physPortp, VPort_t *vport, VirtualFabrics_t *vfs,
	STL_PKEY_ELEMENT *out, uint16_t outLen)
{
	PortData_t *pd = physPortp->portData;
	uint16_t cap = MIN(vport->vnodeInfo.PartitionCap, outLen);
	uint16_t i, slot = 0;
	int dropped = 0;

	/* VPort0 is the physical port identity and always mirrors it. */
	if (!vfs || vport->vportIndex == 0 ||
		(!vport->vfExplicit && !bitset_nset(&pd->vportOnlyVfMember) &&
		!bitset_nset(&pd->vportOnlyFullMember))) {
		memcpy(out, pd->pPKey, outLen * sizeof(STL_PKEY_ELEMENT));
		return 0;
	}

	memset(out, 0, outLen * sizeof(STL_PKEY_ELEMENT));
	for (i = 0; i < cap; ++i)
		out[i].AsReg16 = _vport_pkey_entry(pd, vport, vfs, pd->pPKey[i].AsReg16);

	for (i = cap; i < SM_PKEYS; ++i) {
		uint16_t e = _vport_pkey_entry(pd, vport, vfs, pd->pPKey[i].AsReg16);

		if (!e)
			continue;
		while (slot < cap && (out[slot].AsReg16 || slot == STL_DEFAULT_CLIENT_PKEY_IDX ||
			slot == STL_DEFAULT_FM_PKEY_IDX))
			++slot;
		if (slot < cap)
			out[slot++].AsReg16 = e;
		else
			++dropped;
	}

	if (vport->vfExplicit) {
		uint32_t vf;

		/* Named vFabrics the parent could not hold (parent table truncated). */
		for (vf = 0; (vf = bitset_find_next_one(&vport->vfMember, vf)) != (uint32_t)-1; ++vf) {
			if (!bitset_test(&pd->vfMember, vf))
				++dropped;
		}
	}
	return dropped;
}

void smLogVFs() {
	int					vf, qos;
	VFAppSid_t*			sidp;
	VFAppMgid_t*		mgidp;
	VFDg_t*				mcastGrpp;
	Node_t*				nodep;
	Port_t*				portp;
	int 				i, vl;
	char				*vfp, *qosp;
	cl_map_item_t 		*cl_map_item;
	VirtualFabrics_t *VirtualFabrics = sm_topop->vfs_ptr;

	if (!VirtualFabrics) {
		IB_LOG_INFINI_INFO0("No Virtual Fabric Enabled");
		return;
	}

	IB_LOG_INFINI_INFO_FMT(__func__, "Number of QOS groups %d",
			VirtualFabrics->number_of_qos_all);

	for (qos=0; qos < VirtualFabrics->number_of_qos_all; qos++) {
		qosp = VirtualFabrics->qos_all[qos].name;

		IB_LOG_INFINI_INFO_FMT_VF( qosp, "smLogVFs", "Index= %d, qos_enable= %d, private= %d",
				qos, VirtualFabrics->qos_all[qos].qos_enable,
				VirtualFabrics->qos_all[qos].private_group);
		IB_LOG_INFINI_INFO_FMT_VF( qosp, "smLogVFs", "base_sl= %d, resp_sl= %d, mcast_sl= %d",
				VirtualFabrics->qos_all[qos].base_sl,
				VirtualFabrics->qos_all[qos].resp_sl,
				VirtualFabrics->qos_all[qos].mcast_sl);
		IB_LOG_INFINI_INFO_FMT_VF( qosp, "smLogVFs", "flowControlDisable= %d, percent_bandwidth= %d",
				VirtualFabrics->qos_all[qos].flowControlDisable,
				VirtualFabrics->qos_all[qos].percent_bandwidth);
		IB_LOG_INFINI_INFO_FMT_VF( qosp, "smLogVFs", "priority= %d, preempt_rank= %d",
				VirtualFabrics->qos_all[qos].priority,
				VirtualFabrics->qos_all[qos].preempt_rank);
		IB_LOG_INFINI_INFO_FMT_VF( qosp, "smLogVFs", "pkt_lifetime_mult= %d, hoqlife= %d",
				VirtualFabrics->qos_all[qos].pkt_lifetime_mult,
				VirtualFabrics->qos_all[qos].hoqlife_qos);
		for (vl = 0; vl < STL_MAX_VLS; vl++) {
			if (vl < sm_config.operationalVLs || vl == 15) {
				IB_LOG_INFINI_INFO_FMT_VF( qosp, "smLogVFs", "VL%d hoqlife= %d",
					vl, VirtualFabrics->qos_all[qos].hoqlife_vl_qos[vl]);
			}
		}
	}

	IB_LOG_INFINI_INFO_FMT(__func__, "Number of VFs %d",
			VirtualFabrics->number_of_vfs_all);

	for (vf=0; vf < VirtualFabrics->number_of_vfs_all; vf++) {
		vfp = VirtualFabrics->v_fabric_all[vf].name;
		IB_LOG_INFINI_INFO_FMT_VF( vfp, "smLogVFs", "Index= %d, pkey= 0x%x, security= %d standby= %d",
				VirtualFabrics->v_fabric_all[vf].index, VirtualFabrics->v_fabric_all[vf].pkey,
				VirtualFabrics->v_fabric_all[vf].security, VirtualFabrics->v_fabric_all[vf].standby);

		IB_LOG_INFINI_INFO_FMT_VF( vfp, "smLogVFs", "VF max_mtu_int= %d  max_rate_int= %d  QOS Index= %d ",
				VirtualFabrics->v_fabric_all[vf].max_mtu_int, VirtualFabrics->v_fabric_all[vf].max_rate_int,
				VirtualFabrics->v_fabric_all[vf].qos_index);
		
		IB_LOG_INFINI_INFO_FMT_VF( vfp, "smLogVFs", "VF APPs:");

		IB_LOG_INFINI_INFO_FMT_VF( vfp, "smLogVFs", "\tselect_sa= %d, select_unmatched_sid= %d, select_unmatched_mgid= %d, select_pm= %d",
				VirtualFabrics->v_fabric_all[vf].apps.select_sa,
				VirtualFabrics->v_fabric_all[vf].apps.select_unmatched_sid,
				VirtualFabrics->v_fabric_all[vf].apps.select_unmatched_mgid,
				VirtualFabrics->v_fabric_all[vf].apps.select_pm);

    	for (cl_map_item = cl_qmap_head(&VirtualFabrics->v_fabric_all[vf].apps.sidMap);
        	cl_map_item != cl_qmap_end(&VirtualFabrics->v_fabric_all[vf].apps.sidMap);
        	cl_map_item = cl_qmap_next(cl_map_item)) {
        	sidp = XML_QMAP_VOID_CAST cl_qmap_key(cl_map_item);
			IB_LOG_INFINI_INFO_FMT_VF( vfp, "smLogVFs", "\tservice_id "FMT_U64", service_id_last "FMT_U64" service_id_mask  "FMT_U64"",
						sidp->service_id, sidp->service_id_last, sidp->service_id_mask);
		}

    	for (cl_map_item = cl_qmap_head(&VirtualFabrics->v_fabric_all[vf].apps.mgidMap);
        	cl_map_item != cl_qmap_end(&VirtualFabrics->v_fabric_all[vf].apps.mgidMap);
        	cl_map_item = cl_qmap_next(cl_map_item)) {
        	mgidp = XML_QMAP_VOID_CAST cl_qmap_key(cl_map_item);
			IB_LOG_INFINI_INFO_FMT_VF( vfp, "smLogVFs", "\tmgid " FMT_GID "", mgidp->mgid[0], mgidp->mgid[1]);
		}

		IB_LOG_INFINI_INFO_FMT_VF( vfp, "smLogVFs", "VF Full Members:");
		for (i = 0; i < VirtualFabrics->v_fabric_all[vf].number_of_full_members; i++) {
			IB_LOG_INFINI_INFO_FMT_VF( vfp, "smLogVFs", "\tDeviceGroup: %s\n",VirtualFabrics->v_fabric_all[vf].full_member[i].member);
		}

		if (VirtualFabrics->v_fabric_all[vf].security) {	
			IB_LOG_INFINI_INFO_FMT_VF( vfp, "smLogVFs", "VF Limited Members:");
			for (i = 0; i < VirtualFabrics->v_fabric_all[vf].number_of_limited_members; i++) {
				IB_LOG_INFINI_INFO_FMT_VF( vfp, "smLogVFs", "\tDeviceGroup: %s\n",VirtualFabrics->v_fabric_all[vf].limited_member[i].member);
			}
		}
		for (mcastGrpp = VirtualFabrics->v_fabric_all[vf].default_group; mcastGrpp; 
			 mcastGrpp = mcastGrpp->next_default_group) {
			IB_LOG_INFINI_INFO_FMT_VF( vfp, "smLogVFs", "MC Default Group:");
			IB_LOG_INFINI_INFO_FMT_VF( vfp, "smLogVFs", "\tmc_create=%d, mc_pkey= 0x%x, mc_mtu_int=%d, mc_rate_int=%d",
					mcastGrpp->def_mc_create, mcastGrpp->def_mc_pkey, mcastGrpp->def_mc_mtu_int, mcastGrpp->def_mc_rate_int);
			IB_LOG_INFINI_INFO_FMT_VF( vfp, "smLogVFs", "\tmc_sl=0x%x, mc_qkey= 0x%x, mc_fl=%d, mc_tc=%d",
					mcastGrpp->def_mc_sl, mcastGrpp->def_mc_qkey, mcastGrpp->def_mc_fl, mcastGrpp->def_mc_tc);
	
			cl_map_item_t* cl_map_item;
			for_all_qmap_ptr(&mcastGrpp->mgidMap, cl_map_item, mgidp) {
				IB_LOG_INFINI_INFO_FMT_VF( vfp, "smLogVFs", "\tmcmgid " FMT_GID "", mgidp->mgid[0], mgidp->mgid[1]);
			}
		}
	}

	IB_LOG_INFINI_INFO_FMT(__func__, "SM MasterSL is %d", sm_masterSmSl);

	if (sm_newTopology.num_nodes < 50) {
		for_all_nodes(&sm_newTopology, nodep) {
			if (bitset_nset(&nodep->vfMember)) {
				IB_LOG_INFINI_INFO_FMT(__func__, "Node %s", sm_nodeDescString(nodep));
				bitset_info_log(&nodep->vfMember, "member of VFs");
				bitset_info_log(&nodep->fullPKeyMember, "member is FULL");
			}
	
			for_all_ports(nodep,portp) {
				if (sm_valid_port(portp) &&
					(portp->state > IB_PORT_DOWN) &&
					(bitset_nset(&portp->portData->vfMember))) {
					IB_LOG_INFINI_INFO_FMT(__func__, "Node %s, port= %d"FMT_PN,
						sm_nodeDescString(nodep), portp->index, sm_GetLogPortName(portp));
				bitset_info_log(&portp->portData->vfMember, "member of VFs");
					bitset_info_log(&portp->portData->fullPKeyMember, "member is FULL");
				}
			}
		}
	}

	for (i = 0; i < SM_PKEYS; ++i) {
		if (PKEY_VALUE(defaultPKeys[i]) == 0) {
			break;
		}
		IB_LOG_INFINI_INFO_FMT(__func__, "defaultPkeyEntry %d, pkey= 0x%x", i, defaultPKeys[i]);
	}
}

