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

#include "sm_l.h"
#include "sm_activate.h"

// time after arming when we're in the idle flit propagation window
#define IDLE_FLIT_PROPAGATION_TIME (50 * VTIMER_1_MILLISEC)

//
// API for interacting with sweep_activate()'s retry logic.
//

static uint8_t
_activation_retry_attempts(ActivationRetry_t * retry)
{
	uint8_t r;

	MutexAcquire(&retry->mutex);
	r = retry ? retry->attempts : 0;
	MutexRelease(&retry->mutex);
	return r;
}

static void
_activation_retry_inc_failures(ActivationRetry_t * retry)
{
	if (retry) {
		MutexAcquire(&retry->mutex);
		++ retry->failures;
		MutexRelease(&retry->mutex);
	}
}

static void
_activation_retry_init(ActivationRetry_t * retry)
{
	MutexInitState(&retry->mutex);
	MutexInit(&retry->mutex);
}

static void
_activation_retry_destroy(ActivationRetry_t * retry)
{
	MutexDestroy(&retry->mutex);
}

typedef struct {
	ParallelWorkItem_t item;
	Node_t *nodep;
	ActivationRetry_t * retry;
} ActivateWorkItem_t;

static ActivateWorkItem_t *
_activate_workitem_alloc(Node_t *nodep, ActivationRetry_t * retry, 
	PsWorker_t workfunc)
{
	ActivateWorkItem_t *workitem = NULL;
	if (vs_pool_alloc(&sm_pool, sizeof(ActivateWorkItem_t),
		(void**)&workitem) != VSTATUS_OK) {
		return NULL;
	}
	memset(workitem, 0, sizeof(ActivateWorkItem_t));

	workitem->nodep = nodep;
	workitem->retry = retry;
	workitem->item.workfunc = workfunc;

	return workitem;
}

static void
_activate_workitem_free(ActivateWorkItem_t *workitem)
{
	vs_pool_free(&sm_pool, workitem);
}

static __inline__ int
_needs_reregistration(Node_t * nodep, Port_t * portp, ActivationRetry_t * retry)
{
	// general conditions are only checked on first attempt.
	// on retries, only reregister if it remains pending from previous attempts
	if (_activation_retry_attempts(retry))
		return portp->poportp->registration.reregisterPending;

	// reregister if new sm
	if (topology_passcount < 1) return TRUE;

	// reregister if previous attempts haven't yet succeeded
	if (portp->poportp->registration.reregisterPending) return TRUE;

	// reregister if node/port is new this sweep
	Node_t * oldnodep = sm_find_guid(&old_topology, nodep->nodeInfo.NodeGUID);
	if (!oldnodep) return TRUE;
	Port_t * oldportp = sm_find_node_port(&old_topology, oldnodep, portp->index);
	if (!oldportp) return TRUE;

	// reregister if old port was DOWN
	// (implying we removed its groups/subscriptions)
	return oldportp->state <= IB_PORT_DOWN;
}

static void
_handle_activate_failure(Port_t * portp)
{
	// limit resweeps, if a device consistently can't be activated, it may
	// have a HW or config issue
	if (++portp->portData->numFailedActivate <= ACTIVATE_RETRY_LIMIT)
		sm_request_resweep(1, 1, SM_SWEEP_REASON_ACTIVATE_FAIL);
}

static void
_handle_activate_bounce(Node_t * nodep, Port_t * portp)
{
	if(sm_config.portBounceLogLimit == PORT_BOUNCE_LOG_NO_LIMIT ||
		topology_port_bounce_log_num < sm_config.portBounceLogLimit) {

		IB_LOG_WARN_FMT(__func__, "Arm/activate port for node %s guid " FMT_U64
			" "FMT_STL_PORT": port has bounced since programming start, requesting resweep",
			sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID, STL_PORT_PRINTARGS(portp));

		topology_port_bounce_log_num++;

		if(topology_port_bounce_log_num == sm_config.portBounceLogLimit) {
			IB_LOG_WARN_FMT(__func__,
				"Port bounce log limit of %d reached. Further port bounce events will be suppressed.",
				sm_config.portBounceLogLimit);
		}
	}

	sm_request_resweep(0, 0, SM_SWEEP_REASON_UNEXPECTED_BOUNCE);
}

static void
_handle_activate_retry(Node_t * nodep, Port_t * portp, ActivationRetry_t * retry)
{
	_activation_retry_inc_failures(retry);

	if(_activation_retry_attempts(retry) == sm_config.neighborNormalRetries) {
		IB_LOG_ERROR_FMT(__func__,
			"Port will not go active for node %s nodeGuid "FMT_U64" port %d"FMT_PN" after %d retries",
			sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID, portp->index, sm_GetLogPortName(portp), _activation_retry_attempts(retry));
		_handle_activate_failure(portp);
	}
}

static Status_t
_arm_port(SmMaiHandle_t *ib_fd, Topology_t * topop, Node_t * nodep, Port_t * portp,
	ParallelSweepContext_t *psc)
{
	Status_t status = VSTATUS_OK;
	STL_PORT_INFO portInfo;
	Port_t *dstportp = portp;
	uint32_t madStatus = 0;
	SmpAddr_t addr;

	IB_ENTER(__func__, topop, nodep, portp, 0);

	//do not try to activate ports connected to quarantined nodes
	if(portp->portData->neighborQuarantined) {
		IB_EXIT(__func__, status);
		return (status);
	}

	if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {
		Port_t *swportp;
		swportp = sm_get_port(nodep, 0);
		if (!sm_valid_port(swportp)) {
			IB_LOG_WARN_FMT(__func__, "Failed to get Port 0 of Switch " FMT_U64,
							nodep->nodeInfo.NodeGUID);
			status = VSTATUS_BAD;
			goto bail;
		}
		dstportp = swportp;
	} else {
	}

	portInfo = portp->portData->portInfo;

	if (portInfo.PortStates.s.PortState < IB_PORT_INIT) {
		IB_LOG_WARN_FMT(__func__, "Node %s guid "FMT_U64
			" port %u isn't in INIT state.",
			sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID, portp->index);
		status = VSTATUS_BAD;
		goto bail;
	} else if (portInfo.PortStates.s.PortState > IB_PORT_INIT) {
		IB_LOG_INFINI_INFO_FMT(__func__, "Node %s guid "FMT_U64
			" port %u already armed or active.",
			sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID, portp->index);
		status = VSTATUS_BAD;
		goto bail;
	}

	// Set the "No change" attributes.
	sm_portinfo_nop_init(&portInfo);

	portInfo.PortStates.s.PortState = IB_PORT_ARMED;
	portInfo.LinkDownReason = STL_LINKDOWN_REASON_NONE;
	portInfo.NeighborLinkDownReason = STL_LINKDOWN_REASON_NONE;


	if (sm_is_scae_allowed(nodep))
		portInfo.PortMode.s.IsActiveOptimizeEnabled = 1;

	//
	//  Tell the port its new state.
	//
	smp_addr_set_stl_lr(topop, sm_lid, dstportp->portData->lid, dstportp, &addr);

	psc_unlock(psc);
	status = SM_Set_PortInfo(ib_fd, (1 << 24) | (portp->index),
		&addr, &portInfo, portp->portData->portInfo.M_Key, &madStatus);
	psc_lock(psc);
	if (status != VSTATUS_OK && madStatus != MAD_STATUS_INVALID_ATTRIB) {
		IB_LOG_WARN_FMT(__func__,
			"Cannot set PORTINFO for node %s nodeGuid " FMT_U64
			" port %d"FMT_PN" status=%d", sm_nodeDescString(nodep),
			nodep->nodeInfo.NodeGUID, portp->index, sm_GetLogPortName(portp), status);

	} else if(madStatus == MAD_STATUS_INVALID_ATTRIB &&
		portInfo.PortStates.s.IsSMConfigurationStarted == 0) {
		_handle_activate_bounce(nodep, portp);
	} else if (portInfo.PortStates.s.PortState != IB_PORT_ARMED &&
		!(madStatus == MAD_STATUS_INVALID_ATTRIB)) {

		IB_LOG_WARN_FMT(__func__,
						"Activate port for node %s guid " FMT_U64
						" port %d"FMT_PN": tried to set state to %d but returned %d",
						sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID, portp->index, sm_GetLogPortName(portp),
						IB_PORT_ARMED, portInfo.PortStates.s.PortState);
		// limit resweeps, if a device consistently can't be activated, it may
		// have a HW or config issue
		_handle_activate_failure(portp);
	}

	// To save an additional Set(PortInfo) per port, the HOQLife/XmitQ values may not have been
	// sent for a port in topology_assignments() if at that time the port was not
	// ARMED or ACTIVE since at least one more Set(PortInfo) will be required to move
	// the port to ARMED.  Thus it is necessary to check the request/response
	// XmitQ values here as well
	if (status == VSTATUS_OK &&
		!sm_eq_XmitQ(portInfo.XmitQ, portp->portData->portInfo.XmitQ, STL_MAX_VLS)) {
		IB_LOG_ERROR_FMT(__func__,
			 "XmitQ requested/response value mismatch for node %s guid " FMT_U64
			 " port %d"FMT_PN, sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID,
			 portp->index, sm_GetLogPortName(portp));
		status = VSTATUS_BAD;
	} else if (status == VSTATUS_OK) {
		//
		//  Save the port state and the port info
		//
		portp->state = portInfo.PortStates.s.PortState;
		TRACE_PORT_STATE(nodep, portp);
		portp->portData->portInfo = portInfo;
		sm_set_lft_topology_change(topop, nodep, portp);
		sm_popo_update_port_state(&sm_popo, portp, &portp->portData->portInfo.PortStates);

		// Clear the LED if it was previously turned on.
		psc_unlock(psc);
		sm_enable_port_led(ib_fd, nodep, portp, FALSE);
		psc_lock(psc);
	}

bail:
	IB_EXIT(__func__, status);
	return (status);
}

static Port_t *
_arm_switch(SmMaiHandle_t *ib_fd, Topology_t *topop, Node_t *switchp,
	ParallelSweepContext_t *psc)
{
	Port_t *swportp, *portp;
	const size_t blockSize = sizeof(STL_AGGREGATE) + 8*((sizeof(STL_PORT_INFO) + 7)/8) ;
	const size_t portsPerAggr = STL_MAX_PAYLOAD_SMP_LR / blockSize;
	uint8_t buffer[STL_MAX_PAYLOAD_SMP_LR] = {0};
	STL_AGGREGATE *aggrHdr = (STL_AGGREGATE*)buffer;
	uint8_t resetIndex = 0;
	uint8_t enqueued = 0;
	Status_t status;

	if (!sm_valid_port(swportp = sm_get_port(switchp, 0))) {
		IB_LOG_WARN_FMT(__func__, "Failed to get Port 0 of Switch " FMT_U64,
						switchp->nodeInfo.NodeGUID);
		return swportp;
	}

	for_all_ports(switchp, portp) {
		STL_PORT_INFO *pPortInfo = (STL_PORT_INFO*)aggrHdr->Data;

		if (sm_valid_port(portp) && !(portp->portData->neighborQuarantined)) {
			if (portp->state != IB_PORT_INIT) {
				if (portp->state == IB_PORT_DOWN && portp->portData->linkPolicyViolation) {
					//port marked down administratively for link policy violation but real port state
					//should still be in init, so set linkInitReason here
					sm_set_linkinit_reason(switchp, portp, STL_LINKINIT_OUTSIDE_POLICY);
					psc_unlock(psc);
					sm_enable_port_led(ib_fd, switchp, portp, TRUE);
					psc_lock(psc);
				}

			} else {
				aggrHdr->AttributeID = STL_MCLASS_ATTRIB_ID_PORT_INFO;
				aggrHdr->Result.s.Error = 0;
				aggrHdr->Result.s.Reserved = 0;
				aggrHdr->Result.s.RequestLength = (sizeof(STL_PORT_INFO) + 7)/8;

				aggrHdr->AttributeModifier =  (1<<24) | (uint32_t)portp->index;

				*pPortInfo = portp->portData->portInfo;

				// Set the "No change" attributes.
				sm_portinfo_nop_init(pPortInfo);

				pPortInfo->PortStates.s.PortState = IB_PORT_ARMED;
				pPortInfo->LinkDownReason = STL_LINKDOWN_REASON_NONE;
				pPortInfo->NeighborLinkDownReason = STL_LINKDOWN_REASON_NONE;
				pPortInfo->PortStates.s.LEDEnabled = 0;

				if (sm_is_scae_allowed(switchp))
					pPortInfo->PortMode.s.IsActiveOptimizeEnabled = 1;

				BSWAP_STL_PORT_INFO(pPortInfo);
				aggrHdr = STL_AGGREGATE_NEXT(aggrHdr);

				if (enqueued++ < 1)
					resetIndex = portp->index;
			}
		}

		// Send out the Aggregate.
		if ((enqueued > 0) &&
			(portp->index == switchp->nodeInfo.NumPorts || (enqueued == portsPerAggr))) {
			uint32_t madStatus = 0;
			STL_AGGREGATE *lastSeg = NULL;

			psc_unlock(psc);
			status = SM_Set_Aggregate_LR(ib_fd, (STL_AGGREGATE*)buffer,
				aggrHdr, sm_lid, swportp, sm_config.mkey, &lastSeg, &madStatus);
			psc_lock(psc);

			// Process the results
			if (lastSeg) {
				for (aggrHdr = (STL_AGGREGATE*)buffer; aggrHdr < lastSeg; aggrHdr = STL_AGGREGATE_NEXT(aggrHdr)) {
					Port_t *retPort;

					retPort = sm_get_port(switchp, aggrHdr->AttributeModifier & 0xff);
					if (!retPort) {
						IB_LOG_ERROR_FMT(__func__, "Invalid port number in Set(PortInfo) response for node %s",
										sm_nodeDescString(switchp));
						continue;
					}

					pPortInfo = (STL_PORT_INFO*)aggrHdr->Data;

					// Aggregate fails, re-process this port the old fashion way.
					if (aggrHdr->Result.s.Error) {
						IB_LOG_ERROR_FMT(__func__, "Error on Set(Aggregate) of PortInfo for port %d"FMT_PN" of node %s",
										retPort->index, sm_GetLogPortName(retPort), sm_nodeDescString(switchp));
						// All following Set(PortInfo) in the aggregate weren't processed. Rebuild aggregate from port following failure.
						portp = retPort;
						break;
					}
					BSWAP_STL_PORT_INFO(pPortInfo);


					// Some error cases that allow us to continue working on the Aggregate, but should be handled (taken from sm_activate_port)
					if (pPortInfo->PortStates.s.PortState != IB_PORT_ARMED && pPortInfo->PortStates.s.NeighborNormal != 0) {
						IB_LOG_WARN_FMT(__func__, "Arm port for node %s guid " FMT_U64" port %d"FMT_PN" failed",
										sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID, retPort->index, sm_GetLogPortName(retPort));

						// limit resweeps, if a device consistently can't be activated, it may
						// have a HW or config issue
						if (++retPort->portData->numFailedActivate <= ACTIVATE_RETRY_LIMIT)
							sm_request_resweep(1, 1, SM_SWEEP_REASON_ACTIVATE_FAIL);

						continue;
					}

					if (!sm_eq_XmitQ(pPortInfo->XmitQ, retPort->portData->portInfo.XmitQ, STL_MAX_VLS)) {
						IB_LOG_ERROR_FMT(__func__,
										 "XmitQ requested/response value mismatch for node %s guid " FMT_U64
										 " port %d"FMT_PN, sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID,
										 retPort->index, sm_GetLogPortName(retPort));
						continue;
					}


					retPort->state = pPortInfo->PortStates.s.PortState;
					retPort->portData->portInfo = *pPortInfo;
					if (retPort->state == IB_PORT_ACTIVE)
						retPort->portData->numFailedActivate = 0;

					psc_unlock(psc);
					sm_enable_port_led(ib_fd, switchp, retPort, FALSE);
					psc_lock(psc);
					bitset_clear(&switchp->initPorts, retPort->index);
				}
			} else {
				// Aggregate fell flat on it's face. Reset the port pointer, we'll build another one
				// from the next port.
				IB_LOG_ERROR_FMT(__func__, "Error on Set(Aggregate) for Node "FMT_U64 ":%s, status = %d",
								switchp->nodeInfo.NodeGUID, sm_nodeDescString(switchp), status);
				portp = sm_get_port(switchp, resetIndex);
			}

			// ARM this port manually if we had Aggregate troubles.
			if (!lastSeg || aggrHdr->Result.s.Error) {
				if (sm_valid_port(portp) && _arm_port(ib_fd, topop, switchp, portp,
					psc) != VSTATUS_OK) {
					IB_LOG_ERROR_FMT(__func__, "TT(ta): can't ARM switch %s "
						"nodeGuid "FMT_U64" node index %d port index %d"FMT_PN,
						sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID,
						switchp->index, portp->index, sm_GetLogPortName(portp));
					psc_unlock(psc);
					sm_enable_port_led(ib_fd, switchp, portp, TRUE);
					psc_lock(psc);
				}
			}

			aggrHdr = (STL_AGGREGATE*)buffer;
			enqueued = 0;
		}
	}

	// NULL = Success
	return NULL;
}

Status_t
sm_activate_port(SmMaiHandle_t *fd, Topology_t * topop, Node_t * nodep, Port_t * portp,
	uint8_t forceReregister, ActivationRetry_t * retry)
{
	Status_t status = VSTATUS_OK;
	STL_PORT_INFO portInfo;
	Port_t *dstportp = portp;
	uint32_t madStatus = 0;
	int reregisterable = TRUE;
	SmpAddr_t addr;

	IB_ENTER(__func__, topop, nodep, portp, forceReregister);

	//do not try to activate ports connected to quarantined nodes
	if(portp->portData->neighborQuarantined)
		return VSTATUS_OK;

	if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {
		Port_t *swportp;
		swportp = sm_get_port(nodep, 0);
		if (!sm_valid_port(swportp)) {
			IB_LOG_WARN_FMT(__func__,
				"Failed to find node %s nodeGuid "FMT_U64" port 0",
				sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID);
			sm_enable_port_led(fd, nodep, portp, TRUE);
			IB_EXIT(__func__, VSTATUS_BAD);
			return VSTATUS_BAD;
		}
		dstportp = swportp;

		reregisterable = portp->index == 0 && nodep->switchInfo.u2.s.EnhancedPort0;
	}

	portInfo = portp->portData->portInfo;

	if (portInfo.PortStates.s.PortState < IB_PORT_ARMED) {
		IB_LOG_WARN_FMT(__func__,
			"Node %s nodeGuid "FMT_U64" port %u: state isn't ARMED or ACTIVE; state=%u",
			sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID, portp->index, portInfo.PortStates.s.PortState);
		sm_enable_port_led(fd, nodep, portp, TRUE);
		IB_EXIT(__func__, VSTATUS_BAD);
		return (VSTATUS_BAD);
	}

	if (portInfo.PortStates.s.PortState == IB_PORT_ACTIVE) {
		if (reregisterable && (_needs_reregistration(nodep, portp, retry) || forceReregister)) {
			// In this case, the port is already active but we need to tell it to
			// re-register any multicast groups. This might be because the FM was
			// restarted or because the node just appeared in the fabric and
			// ActiveOptimize is enabled.

			// Indicate that reregistration is pending; will persist across
			// sweeps until it succeeds or is no longer required (e.g. state change)
			portp->poportp->registration.reregisterPending = 1;
		}
		// If the port is already active, we don't need to actually send the MAD.
		portp->state = portInfo.PortStates.s.PortState;
		TRACE_PORT_STATE(nodep, portp);
		portp->portData->numFailedActivate = 0;
		sm_set_lft_topology_change(topop, nodep, portp);
		IB_EXIT(__func__, VSTATUS_OK);
		return (VSTATUS_OK);
	}

	// Set the "No change" attributes.
	sm_portinfo_nop_init(&portInfo);

	portInfo.PortStates.s.PortState = IB_PORT_ACTIVE;

	//
	//  Tell the port its new state.
	//
	smp_addr_set_stl_lr(topop, sm_lid, dstportp->portData->lid, dstportp, &addr);

	status = SM_Set_PortInfo(fd, (1 << 24) | (portp->index),
		&addr, &portInfo, portp->portData->portInfo.M_Key, &madStatus);

	if (status != VSTATUS_OK && madStatus != MAD_STATUS_INVALID_ATTRIB) {
		IB_LOG_WARN_FMT(__func__,
			"Cannot set PORTINFO for node %s nodeGuid "FMT_U64" port %d"FMT_PN": status=%d madStatus=%u",
			sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID, portp->index, sm_GetLogPortName(portp), status, madStatus);
		sm_enable_port_led(fd, nodep, portp, TRUE);
		IB_EXIT(__func__, status);
		return (status);
	}

	// check for failures to activate
	if (portInfo.PortStates.s.PortState != IB_PORT_ACTIVE) {
		if (madStatus == MAD_STATUS_INVALID_ATTRIB && !portInfo.PortStates.s.IsSMConfigurationStarted) {
			_handle_activate_bounce(nodep, portp);
		} else if (madStatus == MAD_STATUS_INVALID_ATTRIB && portp->index > 0 && !portInfo.PortStates.s.NeighborNormal) {
			// check for obvious "neighbor normal not ready" failures
			_handle_activate_retry(nodep, portp, retry);
		} else if (madStatus == MAD_STATUS_INVALID_ATTRIB && portp->index > 0
				&& !portp->portData->portInfo.PortStates.s.NeighborNormal
				&& portInfo.PortStates.s.NeighborNormal) {
			// we have observed NeighborNormal transitioning while the SMA
			// is processing the Set.  if NeighborNormal changed state during
			// this Set, conservatively assume it was a race and trigger a
			// retry.  if it fails on the retry, we'll fall through to the
			// general failure case.
			_handle_activate_retry(nodep, portp, retry);
		} else {
			IB_LOG_WARN_FMT(__func__,
				"Activate port for node %s nodeGuid "FMT_U64" port %d"FMT_PN": tried to set state to %d but returned %d",
				sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID, portp->index, sm_GetLogPortName(portp),
				IB_PORT_ACTIVE, portInfo.PortStates.s.PortState);
			_handle_activate_failure(portp);
		}
	}

	//
	//  Save the port state and the port info
	//
	portp->state = portInfo.PortStates.s.PortState;
	TRACE_PORT_STATE(nodep, portp);
	portp->portData->portInfo = portInfo;
	sm_set_lft_topology_change(topop, nodep, portp);
	sm_popo_update_port_state(&sm_popo, portp, &portp->portData->portInfo.PortStates);
	if (portp->state == IB_PORT_ACTIVE)
		portp->portData->numFailedActivate = 0;

	IB_EXIT(__func__, VSTATUS_OK);
	return (VSTATUS_OK);
}

static Status_t
_activate_switch_via_portinfo(SmMaiHandle_t *fd, Topology_t * topop, Node_t * nodep,
	ActivationRetry_t * retry, ParallelSweepContext_t *psc)
{
	Status_t status;
	Port_t * portp;

	IB_ENTER(__func__, topop, nodep, retry, 0);

	for_all_physical_ports(nodep, portp) {
		if (!sm_valid_port(portp) || portp->state < IB_PORT_ARMED) continue;
		psc_unlock(psc);
		status = sm_activate_port(fd, topop, nodep, portp, FALSE, retry);
		psc_lock(psc);
		if (status != VSTATUS_OK) {
			IB_LOG_WARN_FMT(__func__,
				"Failed to activate node %s nodeGuid "FMT_U64" port 0; status=%u",
				sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID, status);
			if ((status = sm_popo_port_error(&sm_popo, sm_topop, portp, status)) == VSTATUS_TIMEOUT_LIMIT)
				return status;
		}
	}

	IB_EXIT(__func__, VSTATUS_OK);
	return VSTATUS_OK;
}

static Status_t
_activate_switch_via_portstateinfo(SmMaiHandle_t *fd, Topology_t * topop,
	Node_t * nodep, Port_t * port0p, ActivationRetry_t * retry, 
	ParallelSweepContext_t *psc)
{
	Status_t status = VSTATUS_OK;
	int i;

	IB_ENTER(__func__, topop, nodep, retry, 0);

	STL_PORT_STATE_INFO * psi = NULL;
	psc_unlock(psc);
	status = sm_set_node_port_states(fd, topop, nodep, port0p, NULL, IB_PORT_ARMED,
		IB_PORT_ACTIVE, &psi);
	psc_lock(psc);
	if (status != VSTATUS_OK) {
		IB_LOG_WARN_FMT(__func__,
			"Failed Set(PortStateInfo) for node %s nodeGuid "FMT_U64": status=%u",
			sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID, status);

		if ((status = sm_popo_port_error(&sm_popo, sm_topop, port0p, status)) == VSTATUS_TIMEOUT_LIMIT)
			return status;

		// if Set failed, see if we can Get and take advantage of any ports
		// that succeeded
		status = sm_get_node_port_states(fd, topop, nodep, port0p, NULL, &psi, psc);
		if (status != VSTATUS_OK) {
			IB_LOG_WARN_FMT(__func__,
				"Failed Get(PortStateInfo) for node %s nodeGuid "FMT_U64": status=%u",
				sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID, status);

			if ((status = sm_popo_port_error(&sm_popo, sm_topop, port0p, status)) == VSTATUS_TIMEOUT_LIMIT)
				return status;

			// last resort... hit each port individually
			status = _activate_switch_via_portinfo(fd, topop, nodep, retry, psc);
			IB_EXIT(__func__, status);
			return status;
		}
	}

	if (!psi) {
		// success and no buffer?  nothing needed to be done
		IB_EXIT(__func__, VSTATUS_OK);
		return VSTATUS_OK;
	}

	// we have a buffer: either Set succeeded, or it failed and we did a Get
	for(i = 0; i <= nodep->nodeInfo.NumPorts; i++) {
		Port_t * portp = sm_get_port(nodep, i);
		if (!sm_valid_port(portp) || portp->state < IB_PORT_ARMED) continue;

		portp->portData->portInfo.PortStates = psi[i].PortStates;
		portp->state = psi[i].PortStates.s.PortState;
		TRACE_PORT_STATE(nodep, portp);
		sm_set_lft_topology_change(topop, nodep, portp);

		switch (psi[i].PortStates.s.PortState) {
			case IB_PORT_ACTIVE:
				// success
				portp->portData->numFailedActivate = 0;
				break;
			case IB_PORT_ARMED:
				// still armed or never got processed
				if (!psi[i].PortStates.s.IsSMConfigurationStarted) {
					_handle_activate_bounce(nodep, portp);
				} else if (i > 0 && !psi[i].PortStates.s.NeighborNormal) {
					_handle_activate_retry(nodep, portp, retry);
				} else {
					// looks okay; most likely that the Set(PortStateInfo) failed
					// before reaching this port, or that NeighborNormal propagated
					// between the set and get.  attempt directly via Set(PortInfo)
					psc_unlock(psc);
					status = sm_activate_port(fd_topology, topop, nodep, portp, FALSE, retry);
					psc_lock(psc);
					if (status != VSTATUS_OK) {
						IB_LOG_WARN_FMT(__func__,
							"Failed to activate node %s nodeGuid "FMT_U64" port 0: status=%u",
							sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID, status);
						if ((status = sm_popo_port_error(&sm_popo, sm_topop, portp, status)) == VSTATUS_TIMEOUT_LIMIT)
							break;
					}
				}
				break;
			default:
				// state < ARMED: port bounce
				_handle_activate_bounce(nodep, portp);
				break;
		}
	}

	vs_pool_free(&sm_pool, psi);

	IB_EXIT(__func__, status);
	return status;
}

static Status_t
_activate_switch(SmMaiHandle_t *fd, Topology_t * topop, Node_t * nodep,
	ActivationRetry_t * retry, ParallelSweepContext_t *psc)
{
	Status_t status;

	IB_ENTER(__func__, topop, nodep, retry, 0);

	Port_t *port0p = sm_get_port(nodep, 0);
	if (!sm_valid_port(port0p) || port0p->state < IB_PORT_INIT) {
		IB_LOG_WARN_FMT(__func__,
			"Switch %s nodeGuid "FMT_U64" has invalid port 0: unable to activate",
			sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID);

		// fail outright without access to port 0
		IB_EXIT(__func__, VSTATUS_BAD);
		return VSTATUS_BAD;
	}

	// activate port 0 via Set(PortInfo) if
	//   - it's enhanced, AND...
	//       - we're ARMED and retrying (as we only Set(PortStateInfo) on first attempt)
	//       - we're ACTIVE and need a reregistration
	if (  nodep->switchInfo.u2.s.EnhancedPort0
	   && (  (port0p->state == IB_PORT_ARMED && _activation_retry_attempts(retry))
	      || (port0p->state == IB_PORT_ACTIVE && _needs_reregistration(nodep, port0p, retry))))
	{
		psc_unlock(psc);
		status = sm_activate_port(fd, topop, nodep, port0p, FALSE, retry);
		psc_lock(psc);
		if (status != VSTATUS_OK) {
			IB_LOG_WARN_FMT(__func__,
				"Failed to activate node %s nodeGuid "FMT_U64" port 0: status=%u",
				sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID, status);
			if ((status = sm_popo_port_error(&sm_popo, sm_topop, port0p, status)) == VSTATUS_TIMEOUT_LIMIT)
				return status;
		}
	}

	// for remaining switch ports, use PortStateInfo on the first attempt
	status = _activation_retry_attempts(retry)
		? _activate_switch_via_portinfo(fd, topop, nodep, retry,  psc)
		: _activate_switch_via_portstateinfo(fd, topop, nodep, port0p, retry,  psc);

	IB_EXIT(__func__, status);
	return status;
}

static Status_t
_activate_hfi(SmMaiHandle_t *fd, Topology_t * topop, Node_t * nodep,
	ActivationRetry_t * retry, ParallelSweepContext_t *psc)
{
	Status_t status;
	Port_t * portp;

	IB_ENTER(__func__, topop, nodep, retry, 0);

	for_all_ports(nodep, portp) {
		if (!sm_valid_port(portp) || portp->state < IB_PORT_ARMED) continue;
		psc_unlock(psc);
		status = sm_activate_port(fd, topop, nodep, portp, FALSE, retry);
		psc_lock(psc);
		if (status != VSTATUS_OK) {
			IB_LOG_WARN_FMT(__func__,
				"Failed to activate node %s nodeGuid "FMT_U64" port %u: status=%u",
				sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID, portp->index, status);
			if ((status = sm_popo_port_error(&sm_popo, sm_topop, portp, status)) == VSTATUS_TIMEOUT_LIMIT)
				return status;
		}
	}

	IB_EXIT(__func__, VSTATUS_OK);
	return VSTATUS_OK;
}

static Status_t
_arm_node(Topology_t *topop, Node_t *nodep, ParallelSweepContext_t *psc)
{
	Status_t status = VSTATUS_OK;
	Port_t *portp;

	MaiPool_t *mpp = psc_get_mai(psc);
	if (!mpp) {
		IB_LOG_ERROR_FMT(__func__, "Failed to allocate MAI handle.");
		return VSTATUS_NOMEM;
	}

	psc_lock(psc);
	if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH && sm_config.use_aggregates)  {
		_arm_switch(mpp->fd, topop, nodep, psc);
	} else {
		for_all_ports(nodep, portp) {
			if (sm_valid_port(portp) && portp->state == IB_PORT_INIT) {
				status = _arm_port(mpp->fd, topop, nodep, portp, psc);
				if (status != VSTATUS_OK) {
					IB_LOG_ERROR_FMT(__func__, "TT(ta): can't ARM node %s nodeGuid "FMT_U64" node index %d port index %d"FMT_PN,
									sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID, nodep->index, portp->index, sm_GetLogPortName(portp));
					psc_unlock(psc);
					sm_enable_port_led(mpp->fd, nodep, portp, TRUE);
					psc_lock(psc);
					if ((status = sm_popo_port_error(&sm_popo, sm_topop, portp, status)) == VSTATUS_TIMEOUT_LIMIT)
						goto bail;
				} else {
					bitset_clear(&nodep->initPorts, portp->index);
				}
			} else if(sm_valid_port(portp) && portp->state == IB_PORT_DOWN && portp->portData->linkPolicyViolation) {
				//port marked down administratively for link policy violation but real port state
				//should still be in init, so set linkInitReason here
				sm_set_linkinit_reason(nodep, portp, STL_LINKINIT_OUTSIDE_POLICY);
				psc_unlock(psc);
				sm_enable_port_led(mpp->fd, nodep, portp, TRUE);
				psc_lock(psc);
			}
		}
	}

bail:
	psc_unlock(psc);
	psc_free_mai(psc, mpp);
	return status;
}

// Activates a node "efficiently", e.g. leveraging PortStateInfo when available.
static void
_activate_node(ParallelSweepContext_t *psc, 
	ParallelWorkItem_t *pwi)
{
	Status_t status = VSTATUS_OK;

	IB_ENTER(__func__, psc, pwi, 0, 0);
	DEBUG_ASSERT(psc && pwi);

	ActivateWorkItem_t * wi = PARENT_STRUCT(pwi, ActivateWorkItem_t, item);
	Node_t *nodep = wi->nodep;

	MaiPool_t *mpp = psc_get_mai(psc);
	if (!psc || !mpp) {
		IB_LOG_ERROR_FMT(__func__, "Failed to allocate MAI handle.");
		status = VSTATUS_NOMEM;
		goto bail;
	}


	psc_lock(psc);
	if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {
		status = _activate_switch(mpp->fd, sm_topop, nodep, wi->retry, psc);
	} else if (nodep->nodeInfo.NodeType == NI_TYPE_CA) {
		status = _activate_hfi(mpp->fd, sm_topop, nodep, wi->retry, psc);
	}
	psc_unlock(psc);

bail:
	psc_free_mai(psc, mpp);
	psc_set_status(psc, status);
	if (status == VSTATUS_TIMEOUT_LIMIT) psc_stop(psc);
	_activate_workitem_free(wi);

	IB_EXIT(__func__, status);
}

// Activates a node conservatively: one port at a time via PortInfo only.
static void 
_safe_activate_node(ParallelSweepContext_t *psc,
	ParallelWorkItem_t *pwi)
{
	Status_t status = VSTATUS_OK;

	IB_ENTER(__func__, psc, pwi, 0, 0);
	DEBUG_ASSERT(psc && pwi);

	ActivateWorkItem_t * wi = PARENT_STRUCT(pwi, ActivateWorkItem_t, item);
	Port_t *portp = NULL;
	Node_t *nodep = wi->nodep;

	MaiPool_t *mpp = psc_get_mai(psc);
	if (!psc || !mpp) {
		IB_LOG_ERROR_FMT(__func__, "Failed to allocate MAI handle.");
		status = VSTATUS_NOMEM;
	} else {
		psc_lock(psc);
		for_all_ports(nodep, portp) {
			if (!sm_valid_port(portp) || portp->state < IB_PORT_ARMED) continue;
			psc_unlock(psc);
			status = sm_activate_port(mpp->fd, sm_topop, nodep, portp, FALSE, wi->retry);
			psc_lock(psc);
			if (status != VSTATUS_OK) {
				IB_LOG_WARN_FMT(__func__,
					"Failed to activate node %s nodeGuid "FMT_U64" port %u; status=%u",
					sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID, portp->index, status);
				if ((status = sm_popo_port_error(&sm_popo, sm_topop, portp, status)) == VSTATUS_TIMEOUT_LIMIT)
					psc_stop(psc);
				break;
			}
		}
		psc_unlock(psc);

		psc_free_mai(psc, mpp);
	}

	psc_set_status(psc, status);
	_activate_workitem_free(wi);

	IB_EXIT(__func__, status);
}

static Status_t
_activate_all_hfi_first_safe(ParallelSweepContext_t *psc, ActivationRetry_t * retry)
{
	Status_t status = VSTATUS_OK;
	Node_t * nodep;
	ActivateWorkItem_t *awip;

	for_all_ca_nodes(sm_topop, nodep) {
		awip = _activate_workitem_alloc(nodep, retry, _safe_activate_node);
		if (awip == NULL) {
			status = VSTATUS_NOMEM;
			break;
		}
		psc_add_work_item(psc, &awip->item);
	}

	if (status == VSTATUS_OK) for_all_switch_nodes(sm_topop, nodep) {
		awip = _activate_workitem_alloc(nodep, retry, _safe_activate_node);
		if (awip == NULL) {
			status = VSTATUS_NOMEM;
			break;
		}
		psc_add_work_item(psc, &awip->item);
	}

	return status;
}

static Status_t
_activate_all_hfi_first(ParallelSweepContext_t *psc, ActivationRetry_t * retry)
{
	Status_t status = VSTATUS_OK;
	Node_t * nodep;
	ActivateWorkItem_t *awip;

	for_all_ca_nodes(sm_topop, nodep) {
		awip = _activate_workitem_alloc(nodep, retry, _activate_node);
		if (awip == NULL) {
			status = VSTATUS_NOMEM;
			break;
		}
		psc_add_work_item(psc, &awip->item);
	}

	if (status == VSTATUS_OK) for_all_switch_nodes(sm_topop, nodep) {
		awip = _activate_workitem_alloc(nodep, retry, _activate_node);
		if (awip == NULL) {
			status = VSTATUS_NOMEM;
			break;
		}
		psc_add_work_item(psc, &awip->item);
	}

	return status;
}

static Status_t
_activate_all_switch_first(ParallelSweepContext_t *psc, Topology_t * topop, ActivationRetry_t * retry)
{
	Status_t status = VSTATUS_OK;
	Node_t * nodep;
	ActivateWorkItem_t *awip;

	for_all_switch_nodes(sm_topop, nodep) {
		awip = _activate_workitem_alloc(nodep, retry, _activate_node);
		if (awip == NULL) {
			status = VSTATUS_NOMEM;
			break;
		}
		psc_add_work_item(psc, &awip->item);
	}

	if (status == VSTATUS_OK) for_all_ca_nodes(sm_topop, nodep) {
		awip = _activate_workitem_alloc(nodep, retry, _activate_node);
		if (awip == NULL) {
			status = VSTATUS_NOMEM;
			break;
		}
		psc_add_work_item(psc, &awip->item);
	}

	return status;
}

static void
_set_all_reregisters_callback(cntxt_entry_t *cntxt, Status_t status, void *data, Mai_t *mad)
{
	Node_t *nodep = (Node_t *)data;
	Port_t *portp = (nodep ? sm_get_node_end_port(nodep) : NULL);
	boolean skip = (sm_config.skipAttributeWrite & SM_SKIP_WRITE_PORTINFO ? 1 : 0);

	if (!skip && !sm_callback_check(cntxt, status, nodep, portp, mad)) {
		// Handle Failure
	} else if (sm_valid_port(portp)) {
		portp->poportp->registration.reregisterPending = 0;
	}
}

/*
 * Completion callback for SM_Set_VPortInfo_Dispatch() Client Reregister
 * requests (IBTA Annex A18.3.7).  cb_data is the raw VPort_t* the request
 * was issued for.  That memory belongs to the topology the request was
 * issued against and is freed when that topology is replaced, so the
 * pointer is only valid while the dispatcher sweep passcount is unchanged.
 * SM_Set_VPortInfo_Dispatch() marks these requests skip-if-stale, so
 * sm_dispatch_cntxt_callback() never invokes this callback for a response
 * that arrives after the passcount advanced; the caller also advances the
 * passcount (sm_dispatch_orphan_inflight) when its wait times out.
 * sm_callback_check() tolerates NULL nodep/portp (it falls back to
 * cntxt->lid for logging), so no physical Node_t or Port_t pointer needs
 * to be threaded through here.
 *
 * Runs with sm_async_send_rcv_cntxt.lock held, so it must NOT take
 * old_topology_lock (the SA/sweep paths may hold that lock while waiting on
 * this one).  The fields it writes, VPort_t.reregisterPending and
 * reregisterInFlight, are shared with SA threads that run under a read lock,
 * so both sides use the atomic sm_reregister_flag_*() helpers.
 *
 * The request was consumed (reregisterPending exchanged to 0) when the Set was
 * queued, so success changes nothing but reregisterInFlight: clearing
 * reregisterPending here would discard a newer request an SA thread made while
 * this Set was in flight.  A failed Set puts the request back.
 */
static void
_set_all_vport_reregisters_callback(cntxt_entry_t *cntxt, Status_t status, void *data, Mai_t *mad)
{
	VPort_t *vport = (VPort_t *)data;

	if (!sm_callback_check(cntxt, status, NULL, NULL, mad)) {
		// Handle Failure: put the request back so the next sweep retries it.
		if (vport) {
			sm_vport_reregister_pending_set(vport, 1);
			sm_reregister_flag_set(&vport->reregisterInFlight, 0);
		}
	} else if (vport) {
		sm_reregister_flag_set(&vport->reregisterInFlight, 0);
	}
}

/*
 * Re-assert every VPort ClientReregister request that was consumed but whose
 * Set never completed.  Called after a failed dispatch wait: the late
 * callbacks are orphaned (skip-if-stale) and would never put the request back.
 */
static void
_reassert_inflight_vport_reregisters(void)
{
	Node_t *nodep;
	Port_t *physPortp;

	for_all_nodes(&old_topology, nodep) {
		for_all_physical_ports(nodep, physPortp) {
			PortData_t *pd;
			uint32_t v;

			if (!sm_valid_port(physPortp))
				continue;
			pd = physPortp->portData;
			if (!pd || !pd->virtualizationEnabled || !pd->vports)
				continue;
			for (v = 0; v < pd->numVPorts; ++v) {
				VPort_t *vp = &pd->vports[v];

				if (sm_reregister_flag_exchange(&vp->reregisterInFlight, 0))
					sm_vport_reregister_pending_set(vp, 1);
			}
		}
	}
}

Status_t
sm_set_all_reregisters(void)
{
	Node_t *nodep;
	Port_t *portp;
	Status_t status;
	SmpAddr_t addr;


	for_all_nodes(&old_topology, nodep) {
		for_all_end_ports(nodep, portp) {
			if (!sm_valid_port(portp) || portp->state != IB_PORT_ACTIVE) continue;

			if (!portp->poportp->registration.reregisterPending) continue;

			/* Only need to lock the Copy out of the port */
			(void)vs_rdlock(&old_topology_lock);
			STL_PORT_INFO pi = portp->portData->portInfo;
			(void)vs_rwunlock(&old_topology_lock);

			// Set the "No change" attributes.
			sm_portinfo_nop_init(&pi);

			pi.Subnet.ClientReregister = 1;

			smp_addr_set_stl_lr(&old_topology, sm_lid, portp->portData->lid, portp, &addr);
	
			status = SM_Set_PortInfo_Dispatch(fd_topology, (1 << 24) | portp->index,
				&addr, &pi, portp->portData->portInfo.M_Key, nodep, &sm_asyncDispatch,
				_set_all_reregisters_callback, nodep);
			if (status != VSTATUS_OK) {
				IB_LOG_ERROR_FMT(__func__, "Failed to Send Set Client Reregister on port of node %s nodeGuid "FMT_U64" port %u",
					sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID, portp->index);
			}
		}
	}

	status = sm_dispatch_wait(&sm_asyncDispatch);
	if (status != VSTATUS_OK) {
		sm_dispatch_clear(&sm_asyncDispatch);
		IB_LOG_INFINI_INFO_FMT(__func__,
			"Failed to wait on the dispatch queue for Client Reregistration rc: %s",
			cs_convert_status(status));
	}

	/*
	 * IBTA Volume 1, Release 1.4, Annex A18.3.7: a VPort-specific Client
	 * Reregistration is asserted by setting VPortInfo.ClientReregister,
	 * which raises the reregistration event only on the referenced VPort.
	 * Each VPort is Set individually (matching the per-physical-port
	 * granularity above), unlike VirtualizationInfo.ClientReregister which
	 * would broadcast the event to every VPort on the physical port at once.
	 *
	 * Queued via SM_Set_VPortInfo_Dispatch()/sm_asyncDispatch, mirroring the
	 * physical-port loop above: all VPort Sets are fired first (non-blocking),
	 * then drained by a second sm_dispatch_wait() below.  sm_asyncDispatch was
	 * already fully drained by the physical-port sm_dispatch_wait() call above,
	 * so it is safe to reuse rather than declaring a second dispatch queue.
	 */
	{
		Node_t *vnodep;
		Port_t *vphysPortp;
		Status_t vloopStatus = VSTATUS_OK;

		for_all_nodes(&old_topology, vnodep) {
			for_all_physical_ports(vnodep, vphysPortp) {
				PortData_t *pd;
				uint32_t v;

				if (!sm_valid_port(vphysPortp))
					continue;
				pd = vphysPortp->portData;
				if (!pd || !pd->virtualizationEnabled || !pd->vports)
					continue;

				for (v = 0; v < pd->numVPorts; ++v) {
					VPort_t *vport = &pd->vports[v];
					STL_VPORT_INFO vpi;
					SmpAddr_t vaddr;
					uint32_t vamod;
					Status_t vstatus;

					if (!vport->guidValid || !sm_vport_reregister_pending_get(vport))
						continue;

					vpi = vport->vportInfo;
					/*
					 * IBTA Annex A18.4.2.3 Table 636: CPortState==0
					 * ("NoStateChange") is a Set-only sentinel.  This Set
					 * exists purely to raise ClientReregister; it must not
					 * re-send whatever live state happens to be cached in
					 * vport->vportInfo.u1.s.PortState (see sm_activate_all_
					 * vports() above, which owns real state transitions).
					 */
					vpi.u1.s.PortState = 0;
					vpi.u1.s.ClientReregister = 1;

					vamod = ((uint32_t)vport->vportIndex << 16);
					SMP_ADDR_SET_DR(&vaddr, vphysPortp->path);

					/*
					 * Consume the request as the Set is queued (see the
					 * callback): an SA thread that asks again afterwards
					 * leaves the flag set for a later Set.
					 */
					if (!sm_reregister_flag_exchange(&vport->reregisterPending, 0))
						continue;
					sm_reregister_flag_set(&vport->reregisterInFlight, 1);

					vstatus = SM_Set_VPortInfo_Dispatch(fd_topology, vamod, &vaddr,
						&vpi, sm_config.mkey, vnodep, &sm_asyncDispatch,
						_set_all_vport_reregisters_callback, vport);
					if (vstatus != VSTATUS_OK) {
						IB_LOG_ERROR_FMT(__func__,
							"Failed to Send Set Client Reregister on VPort %u of node %s nodeGuid "FMT_U64" port %u",
							vport->vportIndex, sm_nodeDescString(vnodep),
							vnodep->nodeInfo.NodeGUID, vphysPortp->index);
						sm_vport_reregister_pending_set(vport, 1);
						sm_reregister_flag_set(&vport->reregisterInFlight, 0);
						vloopStatus = vstatus;
					}
				}
			}
		}

		status = sm_dispatch_wait(&sm_asyncDispatch);
		if (status != VSTATUS_OK) {
			sm_dispatch_clear(&sm_asyncDispatch);
			/* in-flight requests keep VPort_t* contexts: drop their late callbacks */
			sm_dispatch_orphan_inflight(&sm_asyncDispatch);
			/* their callbacks will not run, so put the consumed requests back */
			_reassert_inflight_vport_reregisters();
			IB_LOG_INFINI_INFO_FMT(__func__,
				"Failed to wait on the dispatch queue for VPort Client Reregistration rc: %s",
				cs_convert_status(status));
		} else if (vloopStatus != VSTATUS_OK) {
			status = vloopStatus;
		}
	}

	return status;
}

/*
 * Completion callback for SM_Set_VPortInfo_Dispatch() PortState-activation
 * requests issued by sm_activate_all_vports() below.  On success, stamp the
 * VPort's cached state from the MAD RESPONSE's PortState field (which the
 * responding CA authoritatively reports) rather than the requested value,
 * and request a Client Reregister (IBTA A18.3.7) only on a genuine
 * transition into Active -- not on every sweep, which would otherwise cause
 * a spurious ClientReregister storm each time this stage runs.
 *
 * Locking: this stage runs against sm_newTopology, which is not visible to
 * SA readers until topology_copy(), and sm_activate_all_vports() drains (or
 * orphans, see sm_dispatch_orphan_inflight()) every request before returning.
 * The callback therefore never races SA readers and must not take
 * old_topology_lock (it runs under sm_async_send_rcv_cntxt.lock).
 */
static void
_activate_all_vports_callback(cntxt_entry_t *cntxt, Status_t status, void *data, Mai_t *mad)
{
	VPort_t *vport = (VPort_t *)data;
	STL_VPORT_INFO vpi;

	if (!sm_callback_check(cntxt, status, NULL, NULL, mad) || !vport) {
		/*
		 * sm_callback_check() has already logged the failure by LID.  Say which
		 * VPort it was and why, so a VPort left out of Active can be found.
		 */
		if (vport) {
			if (status != VSTATUS_OK || mad == NULL)
				VPORT_ACT_DBG(VPORT_ACT_VP_ONLY_FMT "not activated: the "
					"PortState Set got no usable response (%s)\n",
					VPORT_ACT_VP_ONLY_ARGS(vport), cs_convert_status(status));
			else
				VPORT_ACT_DBG(VPORT_ACT_VP_ONLY_FMT "not activated: the "
					"PortState Set was rejected with MAD status 0x%04x\n",
					VPORT_ACT_VP_ONLY_ARGS(vport), (unsigned int)mad->base.status);
		}
		return;
	}

	memcpy(&vpi, stl_mai_get_smp_data(mad), sizeof(STL_VPORT_INFO));
	BSWAP_STL_VPORT_INFO(&vpi);

	vport->vportInfo = vpi;
	if (vpi.u1.s.PortState == IB_PORT_ACTIVE &&
		vport->portState != IB_PORT_ACTIVE) {
		sm_vport_reregister_pending_set(vport, 1);
	}
	if (vpi.u1.s.PortState != IB_PORT_ACTIVE)
		VPORT_ACT_DBG(VPORT_ACT_VP_ONLY_FMT "not activated: the PortState Set "
			"was accepted but the device reports %s (%u), not Active\n",
			VPORT_ACT_VP_ONLY_ARGS(vport),
			StlPortStateToText(vpi.u1.s.PortState),
			(unsigned int)vpi.u1.s.PortState);
	vport->portState = vpi.u1.s.PortState;
}

/*
 * IBTA Volume 1, Release 1.4, Annex A18.3.4/A18.4.2.3: mirror each eligible
 * VPort's PortState onto its parent physical port's state once that parent
 * has reached Active for this sweep.  Unlike the physical port arm/activate
 * state machine, VPorts skip the intermediate Armed step entirely -- Armed
 * exists to protect wire/LFT readiness, which the parent physical port has
 * already handled by the time this stage runs (sweep_activate_vports() is
 * placed immediately after sweep_activate() in sweep_functions[]).
 *
 * Down->Init and any FM-driven "deactivate" transition are intentionally
 * NOT implemented here: per A18.3.4 those are CA/hypervisor-local VPort
 * link-state transitions, not something the SM drives via SubnSet.  When
 * the parent physical port is not Active, this loop simply leaves the
 * VPort's cached state untouched; the next sweep's VPortState Get (see
 * sm_discovery.c) will report whatever the CA has actually done, and this
 * stage will bring the VPort back to Active once the parent recovers.
 *
 * VPort index 0 mirrors the physical port directly (IBTA A18.3.5) and is
 * therefore skipped here; its PortState is implicitly the parent's.
 */
static Status_t
sm_activate_all_vports(void)
{
	Node_t *nodep;
	Port_t *physPortp;
	Status_t status;
	Status_t loopStatus = VSTATUS_OK;
	uint32_t numSent = 0;
	uint32_t numSendFailed = 0;

	for_all_nodes(sm_topop, nodep) {
		for_all_physical_ports(nodep, physPortp) {
			PortData_t *pd;
			uint32_t v;

			uint32_t sent = 0, alreadyActive = 0, notEligible = 0, sendFailed = 0;

			if (!sm_valid_port(physPortp))
				continue;
			pd = physPortp->portData;
			if (physPortp->state != IB_PORT_ACTIVE) {
				/* Only report ports that were set up to carry VPorts. */
				if (nodep->nodeInfo.NodeType == NI_TYPE_CA && pd &&
					pd->virtualizationEnabled && pd->vports)
					VPORT_ACT_DBG(VPORT_LID_PORT_FMT "no VPort of this port is "
						"activated: the physical port is %s (%u), not Active "
						"(%u VPort index(es))\n",
						VPORT_LID_PORT_ARGS(nodep, physPortp),
						StlPortStateToText(physPortp->state),
						(unsigned int)physPortp->state,
						(unsigned int)pd->numVPorts);
				continue;
			}
			if (!pd || !pd->virtualizationEnabled || !pd->vports) {
				if (pd && nodep->nodeInfo.NodeType == NI_TYPE_CA)
					VPORT_ACT_DBG(VPORT_LID_PORT_FMT "no VPort of this port is "
						"activated: %s\n", VPORT_LID_PORT_ARGS(nodep, physPortp),
						!pd->virtualizationEnabled ?
							"virtualization is not enabled on this port (see "
							"the \"VPort discovery:\" lines)" :
							"no VPort was discovered on this port");
				continue;
			}

			for (v = 0; v < pd->numVPorts; ++v) {
				VPort_t *vport = &pd->vports[v];
				STL_VPORT_INFO vpi;
				SmpAddr_t vaddr;
				uint32_t vamod;
				Status_t vstatus;

				/* VPort 0 is the physical port itself, nothing to activate. */
				if (vport->vportIndex == 0)
					continue;

				if (!vport->guidValid || !vport->vportStateValid ||
					vport->lid == STL_LID_RESERVED) {
					++notEligible;
					VPORT_ACT_DBG(VPORT_LID_VP_FMT "not activated: %s\n",
						VPORT_LID_VP_ARGS(nodep, physPortp, vport),
						!vport->guidValid ?
							"the VPort was not discovered (no valid NodeGUID/"
							"PortGUID; see the \"VPort discovery:\" lines)" :
						!vport->vportStateValid ?
							"its VPortState could not be read, so its current "
							"state is unknown (see the \"VPort discovery:\" lines)" :
							"it has no LID (see the \"VPort LID:\" lines)");
					continue;
				}

				/* Only advance a VPort resting in Init or Armed; leave
				 * Down (CA-local transition) and already-Active VPorts
				 * alone so a steady-state sweep sends no VPort MADs. */
				if (vport->portState != IB_PORT_INIT &&
					vport->portState != IB_PORT_ARMED) {
					if (vport->portState == IB_PORT_ACTIVE) {
						++alreadyActive;
					} else {
						++notEligible;
						VPORT_ACT_DBG(VPORT_LID_VP_FMT "not activated: the VPort "
							"is %s (%u); the SM only advances a VPort that is "
							"Init or Armed, a Down VPort is a CA/hypervisor-local "
							"transition (IBTA A18.3.4)\n",
							VPORT_LID_VP_ARGS(nodep, physPortp, vport),
							StlPortStateToText(vport->portState),
							(unsigned int)vport->portState);
					}
					continue;
				}

				vpi = vport->vportInfo;
				vpi.u1.s.PortState = IB_PORT_ACTIVE;

				vamod = ((uint32_t)vport->vportIndex << 16);
				SMP_ADDR_SET_DR(&vaddr, physPortp->path);

				++numSent;
				++sent;
				vstatus = SM_Set_VPortInfo_Dispatch(fd_topology, vamod, &vaddr,
					&vpi, sm_config.mkey, nodep, &sm_asyncDispatch,
					_activate_all_vports_callback, vport);
				if (vstatus != VSTATUS_OK) {
					++sendFailed;
					VPORT_ACT_DBG(VPORT_LID_VP_FMT "not activated: the PortState "
						"Set could not be sent (%s)\n",
						VPORT_LID_VP_ARGS(nodep, physPortp, vport),
						cs_convert_status(vstatus));
					/* Full detail for the first failure only; the rest are
					 * counted and reported once in the summary below. */
					if (numSendFailed++ == 0) {
						IB_LOG_ERROR_FMT(__func__,
							"Failed to Send Set VPortInfo PortState on VPort %u of node %s nodeGuid "FMT_U64" port %u",
							vport->vportIndex, sm_nodeDescString(nodep),
							nodep->nodeInfo.NodeGUID, physPortp->index);
					}
					loopStatus = vstatus;
				}
			}

			VPORT_ACT_DBG(VPORT_LID_PORT_FMT "summary: %u VPort index(es), %u "
				"activation Set(s) sent, %u already Active, %u not eligible, "
				"%u failed to send (responses are checked in the lines that "
				"follow)\n", VPORT_LID_PORT_ARGS(nodep, physPortp),
				(unsigned int)pd->numVPorts, (unsigned int)sent,
				(unsigned int)alreadyActive, (unsigned int)notEligible,
				(unsigned int)sendFailed);
		}
	}

	if (numSendFailed > 1) {
		IB_LOG_ERROR_FMT(__func__,
			"%u of %u VPort activation Sets failed to send (first one logged above)",
			numSendFailed, numSent);
	}

	status = sm_dispatch_wait(&sm_asyncDispatch);
	if (status != VSTATUS_OK) {
		sm_dispatch_clear(&sm_asyncDispatch);
		/* in-flight requests keep VPort_t* contexts: drop their late callbacks */
		sm_dispatch_orphan_inflight(&sm_asyncDispatch);
		IB_LOG_INFINI_INFO_FMT(__func__,
			"Failed to wait on the dispatch queue for VPort activation rc: %s",
			cs_convert_status(status));
		VPORT_ACT_DBG("%u activation Set(s) were sent but the wait for their "
			"responses failed (%s); every VPort whose response did not arrive "
			"is unconfirmed and stays out of Active until the next sweep\n",
			(unsigned int)numSent, cs_convert_status(status));
		return status;
	} else if (loopStatus != VSTATUS_OK) {
		IB_LOG_INFINI_INFO_FMT(__func__,
			"One or more VPort activation Sets failed to queue rc: %s",
			cs_convert_status(loopStatus));
		return loopStatus;
	}
	return VSTATUS_OK;
}

/*
 * Diagnostics for "why did the link of this VPort not come up" (<SmPerfDebug> 2 or greater).
 *
 * A VPort has no link of its own: VPorts share the link of their physical port
 * (IBTA A18.1.2), and a VPort is Active only when that link is Active and the
 * VPort itself has been taken to Active (A18.3.4).  After the VPort stage this
 * reports, per physical port that carries VPorts:
 *   - link not Active: why, with the physical state, offline reason, link down
 *     reasons, neighbor flags, activation failure count, the neighbor port's
 *     state and the state in the previous sweep, and which VPorts depend on it;
 *   - link Active: each VPort that still is not Active, and why;
 *   - link that carried VPorts in the previous sweep and has none now (down,
 *     bounced, or the VPorts were not rediscovered): why.
 * All lines start with "VPort link: ".  The "VPort activate:" lines explain
 * the activation Sets themselves and are not repeated here.
 */
static void
_vport_link_vport_list(const PortData_t *pd, char *buf, size_t len)
{
	uint32_t v;
	size_t used = 0;

	buf[0] = '\0';
	for (v = 0; v < pd->numVPorts && used < len; ++v) {
		const VPort_t *vp = &pd->vports[v];
		int n;

		if (vp->vportIndex == 0 || !vp->guidValid)
			continue;
		n = snprintf(buf + used, len - used, "%s%u(%s)", used ? " " : "",
			(unsigned int)vp->vportIndex,
			vp->vportStateValid ? StlPortStateToText(vp->portState) :
				"state unknown");
		if (n < 0 || (size_t)n >= len - used)
			break;
		used += (size_t)n;
	}
	if (!buf[0])
		snprintf(buf, len, "none");
}

static const char *
_vport_link_reason(const Port_t *portp)
{
	const PortData_t *pd = portp->portData;
	const STL_PORT_INFO *pi = &pd->portInfo;

	if (pd->neighborQuarantined)
		return "the neighbor is quarantined, so the SM does not arm or "
			"activate this link";
	if (pd->linkPolicyViolation)
		return "the link is outside the configured link speed/width policy, "
			"so the SM holds it back";
	if (portp->state <= IB_PORT_DOWN)
		return "the link is Down: nothing is connected, or link training did "
			"not complete (see the physical state and offline reason)";
	if (portp->state == IB_PORT_INIT)
		return "the link is Init: it was not armed this sweep (the arm Set "
			"failed, or the sweep stopped before the arm stage)";
	if (portp->state == IB_PORT_ARMED) {
		if (!pi->PortStates.s.IsSMConfigurationStarted)
			return "the port bounced during activation "
				"(IsSMConfigurationStarted is clear)";
		if (!pi->PortStates.s.NeighborNormal)
			return "the link is Armed but the neighbor has not reached "
				"Normal (the switch side was not armed yet, or its idle "
				"flits had not propagated)";
		return "the link is Armed but the activation Set did not take effect";
	}
	return "the link is in an unexpected state";
}

static void
_vport_link_report_down(Node_t *nodep, Port_t *physPortp, const char *vplist,
	const char *lead)
{
	PortData_t *pd = physPortp->portData;
	const STL_PORT_INFO *pi = &pd->portInfo;
	Node_t *oldnodep = NULL;
	Port_t *oldportp = NULL;
	Port_t *nbrPortp = NULL;
	Node_t *nbrNodep = NULL;
	char prev[64] = "no previous sweep";
	char nbr[200] = "no link partner was recorded for this port";

	if (topology_passcount > 0) {
		oldnodep = sm_find_guid(&old_topology, nodep->nodeInfo.NodeGUID);
		if (oldnodep)
			oldportp = sm_find_node_port(&old_topology, oldnodep,
				physPortp->index);
		snprintf(prev, sizeof(prev), "%s", sm_valid_port(oldportp) ?
			StlPortStateToText(oldportp->state) :
			"not in the previous topology");
	}

	if (sm_valid_port_neighbor(physPortp)) {
		nbrPortp = sm_find_port(sm_topop, physPortp->nodeno, physPortp->portno);
		if (sm_valid_port(nbrPortp))
			nbrNodep = sm_find_port_node(sm_topop, nbrPortp);
		if (nbrNodep)
			snprintf(nbr, sizeof(nbr), "%s port %u is %s (physical %s)",
				sm_nodeDescString(nbrNodep), (unsigned int)nbrPortp->index,
				StlPortStateToText(nbrPortp->state),
				StlPortPhysStateToText(
					nbrPortp->portData->portInfo.PortStates.s.PortPhysicalState));
		else
			snprintf(nbr, sizeof(nbr), "the recorded link partner could not "
				"be found in the topology");
	}

	VPORT_LINK_DBG(VPORT_LID_PORT_FMT "%sthe link is %s (%u), not Active, so "
		"VPort index(es) %s cannot be Active; reason: %s\n",
		VPORT_LID_PORT_ARGS(nodep, physPortp), lead,
		StlPortStateToText(physPortp->state), (unsigned int)physPortp->state,
		vplist, _vport_link_reason(physPortp));
	VPORT_LINK_DBG(VPORT_LID_PORT_FMT "link details: physical state %s, offline "
		"reason %s, LinkDownReason %s, NeighborLinkDownReason %s, NeighborNormal "
		"%u, IsSMConfigurationStarted %u, failed activations %u (early resweeps "
		"stop after %u), state in the previous sweep %s; neighbor: %s\n",
		VPORT_LID_PORT_ARGS(nodep, physPortp),
		StlPortPhysStateToText(pi->PortStates.s.PortPhysicalState),
		pi->PortStates.s.PortPhysicalState == STL_PORT_PHYS_OFFLINE ?
			StlPortOfflineDisabledReasonToText(pi->PortStates.s.OfflineDisabledReason) :
			"n/a",
		StlLinkDownReasonToText(pi->LinkDownReason),
		StlLinkDownReasonToText(pi->NeighborLinkDownReason),
		(unsigned int)pi->PortStates.s.NeighborNormal,
		(unsigned int)pi->PortStates.s.IsSMConfigurationStarted,
		(unsigned int)pd->numFailedActivate, (unsigned int)ACTIVATE_RETRY_LIMIT,
		prev, nbr);
}

/* Link Active: say which VPort links did not come up, and why. */
static void
_vport_link_report_vports(Node_t *nodep, Port_t *physPortp)
{
	PortData_t *pd = physPortp->portData;
	uint32_t v;
	uint32_t total = 0, active = 0;

	for (v = 0; v < pd->numVPorts; ++v) {
		VPort_t *vp = &pd->vports[v];

		if (vp->vportIndex == 0 || !vp->guidValid)
			continue;
		++total;
		if (vp->vportStateValid && vp->portState == IB_PORT_ACTIVE) {
			++active;
			continue;
		}
		VPORT_LINK_DBG(VPORT_LID_VP_FMT "the VPort link is %s after VPort "
			"activation although the physical link is Active: %s\n",
			VPORT_LID_VP_ARGS(nodep, physPortp, vp),
			vp->vportStateValid ? StlPortStateToText(vp->portState) :
				"in an unknown state",
			!vp->vportStateValid ?
				"its VPortState was not read, so the SM did not try to "
				"activate it" :
			vp->portState == IB_PORT_DOWN ?
				"a Down VPort is brought up by the CA/hypervisor, not by "
				"the SM (IBTA A18.3.4)" :
				"the activation Set did not take effect (see the \"VPort "
				"activate:\" lines)");
	}
	VPORT_LINK_DBG(VPORT_LID_PORT_FMT "the link is Active; %u of %u VPort "
		"link(s) are Active\n", VPORT_LID_PORT_ARGS(nodep, physPortp),
		(unsigned int)active, (unsigned int)total);
}

/*
 * A port that carried VPorts in the previous sweep and has none now: the link
 * dropped, the node left, or its VPorts were not rediscovered.
 */
static void
_vport_link_report_lost(Node_t *oldnodep, Port_t *oldportp)
{
	Node_t *nodep;
	Port_t *portp;
	char vplist[192];

	nodep = sm_find_guid(sm_topop, oldnodep->nodeInfo.NodeGUID);
	portp = nodep ? sm_find_node_port(sm_topop, nodep, oldportp->index) : NULL;

	_vport_link_vport_list(oldportp->portData, vplist, sizeof(vplist));

	if (!nodep) {
		VPORT_LINK_DBG(VPORT_LID_PORT_FMT "VPort index(es) %s were discovered "
			"in the previous sweep, but the node is not in this sweep's "
			"topology, so none of their links is up\n",
			VPORT_LID_PORT_ARGS(oldnodep, oldportp), vplist);
		return;
	}
	if (!sm_valid_port(portp)) {
		VPORT_LINK_DBG(VPORT_LID_PORT_FMT "VPort index(es) %s were discovered "
			"in the previous sweep, but the port is not in this sweep's "
			"topology, so none of their links is up\n",
			VPORT_LID_PORT_ARGS(oldnodep, oldportp), vplist);
		return;
	}
	if (portp->portData->virtualizationEnabled && portp->portData->vports)
		return;				/* reported by the main loop */

	if (portp->state == IB_PORT_ACTIVE)
		VPORT_LINK_DBG(VPORT_LID_PORT_FMT "VPort index(es) %s were discovered "
			"in the previous sweep; the link is Active now but no VPort was "
			"discovered on it, so none of their links is up (see the \"VPort "
			"discovery:\" lines)\n", VPORT_LID_PORT_ARGS(nodep, portp), vplist);
	else
		_vport_link_report_down(nodep, portp, vplist, "(VPorts discovered in "
			"the previous sweep) ");
}

void
sm_vport_link_report(void)
{
	Node_t *nodep;
	Port_t *physPortp;

	if (!sm_vport_debug_enabled())
		return;

	for_all_ca_nodes(sm_topop, nodep) {
		for_all_physical_ports(nodep, physPortp) {
			PortData_t *pd;
			char vplist[192];

			if (!sm_valid_port(physPortp))
				continue;
			pd = physPortp->portData;
			if (!pd->virtualizationEnabled || !pd->vports)
				continue;
			if (physPortp->state == IB_PORT_ACTIVE) {
				_vport_link_report_vports(nodep, physPortp);
			} else {
				_vport_link_vport_list(pd, vplist, sizeof(vplist));
				_vport_link_report_down(nodep, physPortp, vplist, "");
			}
		}
	}

	if (topology_passcount > 0) {
		Node_t *oldnodep;
		Port_t *oldportp;

		for_all_ca_nodes(&old_topology, oldnodep) {
			for_all_physical_ports(oldnodep, oldportp) {
				if (!sm_valid_port(oldportp) ||
					!oldportp->portData->virtualizationEnabled ||
					!oldportp->portData->vports)
					continue;
				_vport_link_report_lost(oldnodep, oldportp);
			}
		}
	}
}

/*
 * Sweep-table wrapper for sm_activate_all_vports().  Guards on master-SM
 * state, matching every other sweep_*() driver; the underlying function is
 * best-effort per Oracle guidance -- a failure here does not fail the
 * sweep, but it is not reported as success either: a dispatch timeout or
 * queue failure requests an early resweep (SM_SWEEP_REASON_ACTIVATE_FAIL)
 * and the next sweep's VPortState Get re-reads the real state.
 */
/*
 * Consecutive sweeps in which VPort activation failed.  Physical ports bound
 * their early resweeps with portData->numFailedActivate/ACTIVATE_RETRY_LIMIT;
 * VPort activation reports only an aggregate status (a dispatch stall or a
 * Set that could not be queued), so the same limit is applied to consecutive
 * failing sweeps.  Without it a persistent failure would request a follow-up
 * sweep every 5 seconds forever.
 */
static uint32_t sm_vport_activate_failed_sweeps = 0;

Status_t
sweep_activate_vports(SweepContext_t *sweep_context)
{
	Status_t status;

	(void)sweep_context;

	if (sm_state != SM_STATE_MASTER) {
		sm_vport_activate_failed_sweeps = 0;
		return VSTATUS_NOT_MASTER;
	}

	status = sm_activate_all_vports();
	/* <SmPerfDebug> 2 or greater: say why the link of any VPort did not come up. */
	sm_vport_link_report();
	if (status == VSTATUS_OK) {
		sm_vport_activate_failed_sweeps = 0;
	} else {
		/* Not fatal to the sweep, but never report it as success: the
		 * unconfirmed VPorts are retried by an early follow-up sweep, up to
		 * ACTIVATE_RETRY_LIMIT consecutive times.  After that the normal
		 * sweep timer (and any trap) still retries, without the 5 second
		 * early resweep. */
		if (++sm_vport_activate_failed_sweeps <= ACTIVATE_RETRY_LIMIT) {
			sm_request_resweep(0, 0, SM_SWEEP_REASON_ACTIVATE_FAIL);
		} else if (sm_vport_activate_failed_sweeps == ACTIVATE_RETRY_LIMIT + 1) {
			IB_LOG_WARN_FMT(__func__,
				"VPort activation has failed in %u consecutive sweeps (rc: %s); "
				"no further early resweeps will be requested until it succeeds",
				sm_vport_activate_failed_sweeps - 1, cs_convert_status(status));
		}
	}

	return VSTATUS_OK;
}

static void
_arm_worker(ParallelSweepContext_t *psc, ParallelWorkItem_t *psi)
{
	Status_t status;
	ActivateWorkItem_t *awip = PARENT_STRUCT(psi, ActivateWorkItem_t, item);

	status = _arm_node(sm_topop, awip->nodep, psc);
	if (status == VSTATUS_TIMEOUT_LIMIT) {
		psc_set_status(psc, status);
		psc_stop(psc);
	}

	_activate_workitem_free(awip);
}

Status_t
sweep_arm(SweepContext_t *sweep_context)
{
	Status_t	status = VSTATUS_OK;
	Node_t		*nodep;
	ActivateWorkItem_t *awip;

	IB_ENTER(__func__, 0, 0, 0, 0);

	// If we aren't the master SM, then we go no further.
	if (sm_state != SM_STATE_MASTER) {
		status = VSTATUS_NOT_MASTER;
		goto bail;
	}

	// We are about to activate new nodes, so mark us as sweeping now.
	activateInProgress = 1;
	topology_port_bounce_log_num = 0;

	// Enable the workers.
	psc_go(sweep_context->psc);

	// Transition ports from INIT to ARMED per DN0567

	// Transition all switch nodes to ARMED.
	for_all_switch_nodes(sm_topop, nodep) {
		awip = _activate_workitem_alloc(nodep, 0, _arm_worker);
		if (awip == NULL) {
			status = VSTATUS_NOMEM;
			break;
		}
		psc_add_work_item(sweep_context->psc, &awip->item);
	}

	if (status == VSTATUS_OK) {
		// Wait for the workers to arm all the switch ports.
		status = psc_wait(sweep_context->psc);
	}

	// Transition all CA nodes to ARMED.
	if (status == VSTATUS_OK) {
		for_all_ca_nodes(sm_topop, nodep) {
			awip = _activate_workitem_alloc(nodep, 0, _arm_worker);
			if (awip == NULL) {
				status = VSTATUS_NOMEM;
				break;
			}
			psc_add_work_item(sweep_context->psc, &awip->item);

			// The FM node is the first CA node.  Ensure the successful
			// transition of the FM node to ARMED.
			if (nodep == sm_topop->node_head) {
				// Wait for the worker to arm the FM port.
				status = psc_wait(sweep_context->psc);
				if (status != VSTATUS_OK)
					break;
			}
		}
	}

	if (status == VSTATUS_OK) {
		// Wait for the workers to arm all the ports.
		status = psc_wait(sweep_context->psc);
	} else {
		// In this case, we failed to queue all the work items, so
		// issue a terminate and wait for the workers to quiesce.
		psc_stop(sweep_context->psc);
		(void)psc_wait(sweep_context->psc);
	}

bail:
	// When we get here, we're either done and the work queue is empty
	// or we hit an error and stopped early. Either way, drain the work
	// item queue just to be sure.
	psc_drain_work_queue(sweep_context->psc);
	IB_EXIT(__func__, status);
	return status;
}

Status_t
sweep_activate(SweepContext_t *sweep_context)
{
	Status_t	status = VSTATUS_OK;
	ActivationRetry_t retry = {0};

	IB_ENTER(__func__, 0, 0, 0, 0);

	//	If we aren't the master SM, then we go no further.
	if (sm_state != SM_STATE_MASTER)
		return VSTATUS_NOT_MASTER;

	/* we are about to activate new nodes so mark us as sweeping now */
	activateInProgress = 1;
	topology_port_bounce_log_num = 0;

	// sending of armed idle flits can be delayed by several millis, preventing
	// activation due to NeighborNormal not being set.  simply wait out the
	// expected propagation time to avoid spamming the log with failures due
	// to expected conditions, and to avoid complicating the code with edge
	// cases.  for sweeps proportional to this time, performance isn't critical,
	// and for significantly longer sweeps, this delay is a non-issue
	vs_thread_sleep(IDLE_FLIT_PROPAGATION_TIME);

	_activation_retry_init(&retry);

	// Transition ports from ARMED to ACTIVE per DN0567
	do {

		psc_go(sweep_context->psc);
		retry.failures = 0;

		switch (sm_config.switchCascadeActivateEnable) {
			case SCAE_SW_ONLY:
				// only switches will cascade, as HFI activation should be paced.
				// activate HFIs first to allow traffic flow a bit sooner and
				// switches will implicitly cascade as a result
				status = _activate_all_hfi_first(sweep_context->psc, &retry);
				break;
			case SCAE_ALL:
				// all ports will cascade: do switches first for faster overall
				// cascade at scale, relying on activating switches to implicitly
				// activate hfis
				status = _activate_all_switch_first(sweep_context->psc, sm_topop, &retry);
				break;
			default:
				// failsafe activation: activate ports serially via Set(PortInfo)
				// only. activate HFIs first to allow traffic flow a bit sooner
				status = _activate_all_hfi_first_safe(sweep_context->psc, &retry);
				break;
		}
		if (status == VSTATUS_OK) {
			// Wait for the workers to arm all the ports.
			status = psc_wait(sweep_context->psc);
		} else {
			// In this case, we failed to queue all the work items, so
			// issue a terminate and wait for the workers to quiesce.
			// Note that we preserve the previous status
			psc_stop(sweep_context->psc);
			(void)psc_wait(sweep_context->psc);
		}

		// When we got here, we're either done and the work queue is empty
		// or we hit an error and stopped early. Either way, drain the work
		// item queue just to be sure.
		psc_drain_work_queue(sweep_context->psc);

		if (sm_debug && (retry.failures || retry.attempts))
			IB_LOG_WARN_FMT(__func__, "%u ports failed to go active on "
				"attempt %u", retry.failures, retry.attempts);

		if (retry.failures)
			vs_thread_sleep(MIN(VTIMER_10_MILLISEC * (1 << retry.attempts),
				VTIMER_1S));

	} while ((status != VSTATUS_TIMEOUT_LIMIT) &&
		(status != VSTATUS_UNRECOVERABLE) && (retry.failures &&
		++retry.attempts <= sm_config.neighborNormalRetries));

	if (retry.failures) {
		IB_LOG_ERROR_FMT(__func__, "%d ports failed to go active due to NeighborNormal never being set", retry.failures);
	}

	_activation_retry_destroy(&retry);
	return status;
}
