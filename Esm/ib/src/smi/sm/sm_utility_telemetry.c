/* BEGIN_ICS_COPYRIGHT7 ****************************************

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

/*
 * Fat-tree telemetry exchange helper functions.
 *
 * These functions configure per-port and switch-wide telemetry exchange CSRs
 * for fat-tree and hierarchical fat-tree topologies.  They are called from
 * sm_fattree.c and sm_hierarchical_fattree.c.  Public declarations live in
 * sm_l.h.
 */

#include "sm_l.h"


/*
 * Maximum tag-buffer packet queue depth (LCT input cap) per operational VL count.
 *
 * Derived from the MYR firmware tag-buffer block allocation table
 * (s_tagBufVlConfig[] in myrPortUtil.c).  Each active data VL receives
 * `blocks` 64-entry RAM pages plus 3 pipeline registers, giving:
 *
 *   max_entries = blocks * 64 + 3
 *
 * Index 0 is unused (opVl=0 is invalid); indices 1-8 correspond to the
 * number of operational VLs programmed by the FM.  Any LCT threshold
 * programmed above this value can never be reached by hardware and
 * effectively disables that congestion level.
 *
 * Note: the 4-VL entry (1411) differs from the MYR HAS A.9.5 value (1347)
 * because firmware redistributes 4 blocks from VL15 to the 4 active data
 * VLs (22 blocks each instead of 21) -- a post-HAS tuning decision.
 */
const uint32_t stl_lct_max_by_op_vl[9] = {
	0,     /* [0] invalid -- opVl=0 is not a legal operational VL count */
	4035,  /* [1] 1 VL:  63 blocks * 64 + 3 */
	2627,  /* [2] 2 VLs: 41 blocks * 64 + 3 */
	1795,  /* [3] 3 VLs: 28 blocks * 64 + 3 */
	1411,  /* [4] 4 VLs: 22 blocks * 64 + 3 */
	1091,  /* [5] 5 VLs: 17 blocks * 64 + 3 */
	899,   /* [6] 6 VLs: 14 blocks * 64 + 3 */
	771,   /* [7] 7 VLs: 12 blocks * 64 + 3 */
	707,   /* [8] 8 VLs: 11 blocks * 64 + 3 */
};

/* Rejects coord values that would overflow either the hardware arrays
 * (size STL_TELEM_MAX_COORD, accessed as [coord-1]) or the XML config array
 * (size MAX_SUPPORTED_TELEM_COORD_XML, accessed as [coord]).  Both bounds are
 * checked independently so the guard remains correct if either constant changes.
 * Valid range for functions that require an active coordinate: [1, STL_TELEM_MAX_COORD].
 * sm_fattree_set_telemetry_port_info() allows coord=0 (disables telemetry) and
 * must not use this macro. */
#define SM_TELEM_COORD_INVALID(coord) \
	((coord) <= 0 || (coord) > STL_TELEM_MAX_COORD || (coord) >= MAX_SUPPORTED_TELEM_COORD_XML)

/*
 * Set the VLr-to-TVL map fields in a TX port block.
 *
 * HFI-connected switch ports require a VLr-to-TVL map so the switch can
 * determine which TVL to use when selecting between egress ports.  The TVL
 * is derived from the ingress port's VLr-to-TVL map entry for the packet's
 * virtual lane.  VLr0-VLr5 are mapped round-robin across the active
 * operational VLs; VLr6 and VLr7 are set to 0x7 (no congestion information
 * available for these VLs).
 *
 * opVl=0 is invalid (division by zero); the function returns without
 * modifying teb in that case.  Call sites should still validate opVl
 * and log an error before invoking this helper.
 */
static __inline__ void sm_telem_set_vlr_tvl_map(STL_SWITCH_TELEM_EXG_TX_PORT_BLK *teb, uint8_t opVl)
{
	if (teb == NULL || opVl == 0)
		return;
	teb->Vlr2TvlMap.s.Vlr0Tvl = (uint8_t)(0 % opVl) & 0x7;
	teb->Vlr2TvlMap.s.Vlr1Tvl = (uint8_t)(1 % opVl) & 0x7;
	teb->Vlr2TvlMap.s.Vlr2Tvl = (uint8_t)(2 % opVl) & 0x7;
	teb->Vlr2TvlMap.s.Vlr3Tvl = (uint8_t)(3 % opVl) & 0x7;
	teb->Vlr2TvlMap.s.Vlr4Tvl = (uint8_t)(4 % opVl) & 0x7;
	teb->Vlr2TvlMap.s.Vlr5Tvl = (uint8_t)(5 % opVl) & 0x7;
	/* VLr6 and VLr7: no congestion information available for these VLs */
	teb->Vlr2TvlMap.s.Vlr6Tvl = 0x7;
	teb->Vlr2TvlMap.s.Vlr7Tvl = 0x7;
}

/*
 * Validate and round a telemetry scaling period value to the nearest legal
 * multiple of MIN_CREDIT_RETURN_TIMER.  Returns 0 (no telemetry generated
 * for the coordinate) when the input is zero.
 */
static uint16_t sm_process_telemetry_scaling_period(char *infoString, uint16_t scalingPeriod) {
	IB_ENTER(__func__, infoString, scalingPeriod, 0, 0);
	uint16_t processedScalingPeriod = 0;
	// Scaling period must be a multiple of the credit return timer. If the value is 0, then no
	// telemetry is generated for the coordinate.
	if ((scalingPeriod % MIN_CREDIT_RETURN_TIMER) != 0) {
		uint16_t temp = (uint16_t)(scalingPeriod / MIN_CREDIT_RETURN_TIMER) + 1;
		if (temp > 0xFFFF/MIN_CREDIT_RETURN_TIMER) { // Check for overflow
			temp = 0xFFFF/MIN_CREDIT_RETURN_TIMER;
		}
		processedScalingPeriod = temp * MIN_CREDIT_RETURN_TIMER;
		if (sm_config.telem_exchange.debug) {
			IB_LOG_WARN_FMT(__func__, "%s scaling period (%d) not multiple of credit return timer in configuration."
				" Setting to minimum %d clock cycle", infoString, scalingPeriod, processedScalingPeriod);
		}
	} else {
		processedScalingPeriod = scalingPeriod;
	}
	IB_EXIT(__func__, processedScalingPeriod);
	return processedScalingPeriod;
}

void sm_add_port_to_downstream_port_enable(STL_SWITCH_TELEM_EXG_CONFIG *tec, int portIndex, STL_TELEM_SRC_SEL_COORD coord) {
	IB_ENTER(__func__, tec, portIndex, coord, 0);
	if (portIndex <= 0 || portIndex > MAX_RADIX_ATOMIC_INDEX_MYR) {
		IB_LOG_ERROR_FMT(__func__, "portIndex %d out of valid range [1, %d]", portIndex, MAX_RADIX_ATOMIC_INDEX_MYR);
		IB_EXIT(__func__, 0);
		return;
	}
	if (SM_TELEM_COORD_INVALID(coord)) {
		IB_LOG_ERROR_FMT(__func__, "coord %d out of valid range [1, %d]", coord, STL_TELEM_MAX_COORD);
		IB_EXIT(__func__, 0);
		return;
	}
	if (portIndex > (MAX_RADIX_ATOMIC_INDEX_MYR/2)) {
		// Ports 49-96 in High
		tec->DownstreamPortEnable[coord-1].High.AsReg64 |= (uint64_t)((uint64_t)(1) << (portIndex - ((MAX_RADIX_ATOMIC_INDEX_MYR/2)) - 1));
	} else {
		// Ports 1-48 in Low
		tec->DownstreamPortEnable[coord-1].Low.AsReg64 |= (uint64_t)((uint64_t)(1) << (portIndex - 1));
	}
	IB_EXIT(__func__, 0);
	return;
}

// Set per-port TelemSrcSel fields in *pie (staging buffer, not portData).
// Coord=0 is valid here: per MYR HAS, coord=0 disables telemetry on this port
// (Tx: do not send telemetry; Rx: apply value 0 to all TVLs).
// Coordinates 1-3 are the active ring coordinates configured via the CSR function
// sm_fattree_set_port_downstream_telemetry_csr(), which rejects coord<=0.
Status_t sm_fattree_set_telemetry_port_info(Node_t *nodep, Port_t *pPort,
	STL_TELEM_SRC_SEL_COORD coord, STL_PORT_INFO_EXTENSION *pie) {
	IB_ENTER(__func__, nodep, pPort, coord, 0);
	if ((coord) > STL_TELEM_MAX_COORD || (coord) >= MAX_SUPPORTED_TELEM_COORD_XML) {
		IB_LOG_ERROR_FMT(__func__, "Invalid coordinate %d for switch %s "FMT_STL_PORT,
			coord, sm_nodeDescString(nodep), STL_PORT_PRINTARGS(pPort));
		IB_EXIT(__func__, VSTATUS_BAD);
		return VSTATUS_BAD;
	}
	if (pie) {
		pie->TelemSrcSel.s.DropEnAge = sm_config.telem_exchange.enable_drop_age & 0x1;
		pie->TelemSrcSel.s.IncEnAge = sm_config.telem_exchange.enable_inc_age & 0x1;
		pie->TelemSrcSel.s.MaxAge = sm_config.telem_exchange.max_age & 0x7;
		pie->TelemSrcSel.s.TelemSrcSel = sm_config.telem_exchange.telem_src_sel & 0x1;
		pie->TelemSrcSel.s.Coord = coord & 0x3;
	}
	IB_EXIT(__func__, VSTATUS_OK);
	return VSTATUS_OK;
}

Status_t sm_fattree_set_port_downstream_telemetry_csr(Topology_t *topop, Node_t *nodep, Port_t *pPort, STL_SWITCH_TELEM_EXG_CONFIG *tec,
	STL_SWITCH_TELEM_EXG_TX_PORT_BLK *teb, STL_TELEM_SRC_SEL_COORD coord, uint32_t downStreamPortCount) {
	IB_ENTER(__func__, nodep, pPort, coord, downStreamPortCount);
	uint32_t scalingThresholdMaxValue = 0;
	if (downStreamPortCount > STL_MAX_PORTS) {
		IB_LOG_ERROR_FMT(__func__, "Invalid number of downstream ports %d for switch %s "FMT_STL_PORT,
			downStreamPortCount, sm_nodeDescString(nodep), STL_PORT_PRINTARGS(pPort));
		IB_EXIT(__func__, VSTATUS_BAD);
		return VSTATUS_BAD;
	}

	if (SM_TELEM_COORD_INVALID(coord)) {
		IB_LOG_ERROR_FMT(__func__, "Invalid coordinate %d for switch %s "FMT_STL_PORT,
			coord, sm_nodeDescString(nodep), STL_PORT_PRINTARGS(pPort));
		IB_EXIT(__func__, VSTATUS_BAD);
		return VSTATUS_BAD;
	}

	char buffer[128];
	if (sm_config.telem_exchange.debug) {
		sprintf(buffer, "Switch %s port %d coordinate %d ", sm_nodeDescString(nodep), pPort->index, coord);
	}

	if (coord == STL_TELEM_SRC_SEL_COORD_1) {
		tec->ConfigurableAverageScalingPeriod.s.ArPeriod1 = sm_process_telemetry_scaling_period(buffer, sm_config.telem_exchange.c1_scaling_period);
		scalingThresholdMaxValue = tec->ConfigurableAverageScalingPeriod.s.ArPeriod1 * downStreamPortCount;
	} else if (coord == STL_TELEM_SRC_SEL_COORD_2) {
		tec->ConfigurableAverageScalingPeriod.s.ArPeriod2 = sm_process_telemetry_scaling_period(buffer, sm_config.telem_exchange.c2_scaling_period);
		scalingThresholdMaxValue = tec->ConfigurableAverageScalingPeriod.s.ArPeriod2 * downStreamPortCount;
	} else if (coord == STL_TELEM_SRC_SEL_COORD_3) {
		tec->ConfigurableAverageScalingPeriod.s.ArPeriod3 = sm_process_telemetry_scaling_period(buffer, sm_config.telem_exchange.c3_scaling_period);
		scalingThresholdMaxValue = tec->ConfigurableAverageScalingPeriod.s.ArPeriod3 * downStreamPortCount;
	}

	// The range for SCALING_THRESHOLD_* is 0 to (Downstream_Port_Enable * CFG_AR_CFLIT_INJECTION)
	// Calculated in the block above. The next block converts the range given in the XML to the range used by the switch.
	uint32_t processedScalingThreshold[MAX_SUPPORTED_TELEM_THRESHOLD_PER_COORD_XML];
	if (sm_config.telem_exchange.scaling_algorithm == STL_LINEAR_SCALE) {
		// sm_config.telem_exchange.scaling_threshold is a 0-indexed array where index 1 is coordinate 1.
		if (sm_convertRangeToProportionalScale(sm_config.telem_exchange.scaling_threshold[coord], MAX_SUPPORTED_TELEM_THRESHOLD_PER_COORD_XML,
			STL_CONG_TELEM_THRESHOLD_LOW_XML, STL_CONG_TELEM_THRESHOLD_HIGH_XML,
			0, scalingThresholdMaxValue, processedScalingThreshold) != VSTATUS_OK) {
			IB_LOG_ERROR_FMT(__func__, "Failed to convert scaling threshold for switch %s "FMT_STL_PORT" coordinate %d",
				sm_nodeDescString(nodep), STL_PORT_PRINTARGS(pPort), coord);
			IB_EXIT(__func__, VSTATUS_BAD);
			return VSTATUS_BAD;
		}
	}

	// fm_xml.c ensures that MAX_SUPPORTED_TELEM_THRESHOLD_PER_COORD_XML number of threshold values are configured
	// in the configuration file for linear threshold method.
	if (MAX_SUPPORTED_TELEM_THRESHOLD_PER_COORD_XML < ((STL_TELEM_MAX_SCALING_THRESHOLD * STL_TELEM_SCALING_THRESHOLD_PER_REG) -1)) {
		IB_LOG_ERROR_FMT(__func__, "Insufficient number of scaling thresholds %d for switch %s "FMT_STL_PORT" coordinate %d",
			MAX_SUPPORTED_TELEM_THRESHOLD_PER_COORD_XML, sm_nodeDescString(nodep), STL_PORT_PRINTARGS(pPort), coord);
		IB_EXIT(__func__, VSTATUS_BAD);
		return VSTATUS_BAD;
	}
	int i;
	uint32_t threshold;
	for (i = 0; i < MAX_SUPPORTED_TELEM_THRESHOLD_PER_COORD_XML; i++) {
		// Clamp threshold to no more than a 19 bit value, if we go over, make it the max value
		threshold = MIN(processedScalingThreshold[i], 0x7FFFF);

		// ScaleThreshCoord array is 0-indexed where index 0 is coordinate 1
		if (i % STL_TELEM_SCALING_THRESHOLD_PER_REG == 0) {
			tec->ScaleThreshCoord[coord-1].ScaleThresh[i/STL_TELEM_SCALING_THRESHOLD_PER_REG].s.ScaleThreshAC1 = threshold;
		} else if (i % STL_TELEM_SCALING_THRESHOLD_PER_REG == 1) {
			tec->ScaleThreshCoord[coord-1].ScaleThresh[i/STL_TELEM_SCALING_THRESHOLD_PER_REG].s.ScaleThreshBC1 = threshold;
		} else if (i % STL_TELEM_SCALING_THRESHOLD_PER_REG == 2) {
			tec->ScaleThreshCoord[coord-1].ScaleThresh[i/STL_TELEM_SCALING_THRESHOLD_PER_REG].s.ScaleThreshCC1 = threshold;
		}
	}

	IB_EXIT(__func__, VSTATUS_OK);
	return VSTATUS_OK;
}

Status_t sm_fattree_set_port_vlr_to_tvl_map(Topology_t *topop, Node_t *nodep, Port_t *pPort, STL_SWITCH_TELEM_EXG_TX_PORT_BLK *teb) {
	IB_ENTER(__func__, nodep, pPort, 0, 0);
	uint8_t opVl = pPort->portData->vl1;

	if (opVl == 0 || opVl > 6) {
		IB_LOG_ERROR_FMT(__func__, "Invalid operational VL count %u for switch %s "FMT_STL_PORT"; cannot configure VLr-to-TVL map",
			opVl, sm_nodeDescString(nodep), STL_PORT_PRINTARGS(pPort));
		IB_EXIT(__func__, VSTATUS_BAD);
		return VSTATUS_BAD;
	}

	sm_telem_set_vlr_tvl_map(teb, opVl);

	IB_EXIT(__func__, VSTATUS_OK);
	return VSTATUS_OK;
}

Status_t sm_fattree_set_port_vl_to_tvl_map(Topology_t *topop, Node_t *nodep, Port_t *pPort, STL_SWITCH_TELEM_EXG_TX_PORT_BLK *teb) {
	IB_ENTER(__func__, nodep, pPort, 0, 0);
	uint8_t opVl = pPort->portData->vl1;
	uint8_t idx = 0;

	if (opVl == 0 || opVl > 6) {
		IB_LOG_ERROR_FMT(__func__, "Invalid operational VL count %u for switch %s "FMT_STL_PORT"; cannot configure VL-to-TVL map",
			opVl, sm_nodeDescString(nodep), STL_PORT_PRINTARGS(pPort));
		IB_EXIT(__func__, VSTATUS_BAD);
		return VSTATUS_BAD;
	}

	teb->Vlt2TvlSel.s.Vlt2TvlSel0 = ((uint8_t)(1) << ((idx++) % opVl)) & 0xFF;
	teb->Vlt2TvlSel.s.Vlt2TvlSel1 = ((uint8_t)(1) << ((idx++) % opVl)) & 0xFF;
	teb->Vlt2TvlSel.s.Vlt2TvlSel2 = ((uint8_t)(1) << ((idx++) % opVl)) & 0xFF;
	teb->Vlt2TvlSel.s.Vlt2TvlSel3 = ((uint8_t)(1) << ((idx++) % opVl)) & 0xFF;
	teb->Vlt2TvlSel.s.Vlt2TvlSel4 = ((uint8_t)(1) << ((idx++) % opVl)) & 0xFF;
	teb->Vlt2TvlSel.s.Vlt2TvlSel5 = ((uint8_t)(1) << ((idx++) % opVl)) & 0xFF;

	IB_EXIT(__func__, VSTATUS_OK);
	return VSTATUS_OK;
}

void sm_disable_port_telemetry(Topology_t *topop, Node_t *nodep, uint8_t portIndex,
	STL_SWITCH_TELEM_EXG_CONFIG *tec, STL_SWITCH_TELEM_EXG_TX_PORT_BLK *teb,
	STL_PORTMASK *portmask, STL_PORT_INFO_EXTENSION *pie) {
	IB_ENTER(__func__, nodep, portIndex, 0, 0);
	Port_t *pPort = NULL;

	if (nodep->nodeInfo.NodeType != NI_TYPE_SWITCH) {
		IB_LOG_ERROR_FMT(__func__, "Invalid node type %d for switch %s port %d",
			nodep->nodeInfo.NodeType, sm_nodeDescString(nodep), portIndex);
		IB_EXIT(__func__, 0);
		return;
	}

	if (portIndex > MAX_STL_PORTS) {
		IB_LOG_ERROR_FMT(__func__, "Invalid port index %d for switch %s",
			portIndex, sm_nodeDescString(nodep));
		IB_EXIT(__func__, 0);
		return;
	}
	pPort = sm_find_port(topop, nodep->index, portIndex);
	if (!pPort) {
		IB_LOG_ERROR_FMT(__func__, "Invalid port %d for switch %s",
			portIndex, sm_nodeDescString(nodep));
		IB_EXIT(__func__, 0);
		return;
	}

	memset((void*)portmask, 0, sizeof(STL_PORTMASK) * STL_MAX_PORTMASK);
	memset((void*)teb, 0, sizeof(STL_SWITCH_TELEM_EXG_TX_PORT_BLK));

	StlAddPortToPortMask(portmask, portIndex);

	uint8_t opVl = pPort->portData->vl1;
	if (opVl == 0 || opVl > 6) {
		IB_LOG_WARN_FMT(__func__, "Invalid operational VL count %u for switch %s port %d; "
			"defaulting VLr-to-TVL map to 1 VL",
			opVl, sm_nodeDescString(nodep), portIndex);
		opVl = 1;	/* minimum: at least 1 VL is always present */
	}

	/*
	 * Even when telemetry is disabled, HFI-connected ports require a valid
	 * VLr-to-TVL map so the switch can steer inbound HFI traffic to the
	 * correct TVL.  Writing all-7 (no-congestion sentinel) was incorrect
	 * because it prevents the switch from selecting a TVL for live traffic.
	 */
	sm_telem_set_vlr_tvl_map(teb, opVl);

	teb->Vlt2TvlSel.s.Vlt2TvlSel0 = 0;
	teb->Vlt2TvlSel.s.Vlt2TvlSel1 = 0;
	teb->Vlt2TvlSel.s.Vlt2TvlSel2 = 0;
	teb->Vlt2TvlSel.s.Vlt2TvlSel3 = 0;
	teb->Vlt2TvlSel.s.Vlt2TvlSel4 = 0;
	teb->Vlt2TvlSel.s.Vlt2TvlSel5 = 0;

	sm_fattree_set_telemetry_port_info(nodep, pPort, STL_TELEM_SRC_SEL_COORD_0, pie);
	// Downstream port enable, scaling period and thresholds are switch-wide settings
	// preserved in tec (TelemetryExchangeConfig) and are not cleared per-port.
	IB_EXIT(__func__, 0);
}

void sm_dump_telemetry_exchange_csr(Node_t *nodep, Port_t *pPort, STL_PORTMASK *portmask,
	STL_SWITCH_TELEM_EXG_CONFIG *tec, STL_SWITCH_TELEM_EXG_TX_PORT_BLK *teb)
{
	IB_ENTER(__func__, nodep, pPort, 0, 0);
	if (!tec) {
		IB_LOG_INFINI_INFO_FMT(__func__, "Invalid telemetry exchange config pointers for node %s port %d"FMT_PN".",
			sm_nodeDescString(nodep), pPort->index, sm_GetLogPortName(pPort));
		IB_EXIT(__func__, 0);
		return;
	}

	if (!teb) {
		IB_LOG_INFINI_INFO_FMT(__func__, "Invalid telemetry exchange Tx port block config pointers for node %s port %d"FMT_PN".",
			sm_nodeDescString(nodep), pPort->index, sm_GetLogPortName(pPort));
		IB_EXIT(__func__, 0);
		return;
	}

	if (!portmask) {
		IB_LOG_INFINI_INFO_FMT(__func__, "Invalid port select mask pointer for node %s port %d"FMT_PN".",
			sm_nodeDescString(nodep), pPort->index, sm_GetLogPortName(pPort));
		IB_EXIT(__func__, 0);
		return;
	}

	IB_LOG_INFINI_INFO_FMT(__func__, "Telemetry configuration for switch %s port %d"FMT_PN" is following:",
		sm_nodeDescString(nodep), pPort->index, sm_GetLogPortName(pPort));
	IB_LOG_INFINI_INFO_FMT(__func__, "Port Select Mask:");

	// Dump portmask
	int i = 0;
	for (i = 0; i < STL_MAX_PORTMASK; i++) {
		IB_LOG_INFINI_INFO_FMT(__func__, "  Mask[%d]: 0x%016lx", i, portmask[i]);
	}

	IB_LOG_INFINI_INFO_FMT(__func__, "Telemetry Exchange Config:");
	for (i = 0; i < STL_TELEM_MAX_COORD; i++) {
		IB_LOG_INFINI_INFO_FMT(__func__, "  DownstreamPortEnable[%d]: Low: 0x%016lx, High: 0x%016lx", i,
			tec->DownstreamPortEnable[i].Low.AsReg64,
			tec->DownstreamPortEnable[i].High.AsReg64);
	}

	IB_LOG_INFINI_INFO_FMT(__func__, "Scaling period: ArPeriod3 - %d, ArPeriod2 - %d, ArPeriod1 - %d.",
		tec->ConfigurableAverageScalingPeriod.s.ArPeriod3,
		tec->ConfigurableAverageScalingPeriod.s.ArPeriod2,
		tec->ConfigurableAverageScalingPeriod.s.ArPeriod1);

	IB_LOG_INFINI_INFO_FMT(__func__, "Scaling threshold:");
	for (i = 0; i < STL_TELEM_MAX_COORD; i++) {
		int j = 0;
		for (j = 0; j < STL_TELEM_MAX_SCALING_THRESHOLD; j++) {
			IB_LOG_INFINI_INFO_FMT(__func__, "  ScalingThreshold[%d][%d]: ScaleThreshCC1 - %d, ScaleThreshBC1 - %d, ScaleThreshAC1 - %d.", i, j,
				tec->ScaleThreshCoord[i].ScaleThresh[j].s.ScaleThreshCC1,
				tec->ScaleThreshCoord[i].ScaleThresh[j].s.ScaleThreshBC1,
				tec->ScaleThreshCoord[i].ScaleThresh[j].s.ScaleThreshAC1);
		}
	}

	IB_LOG_INFINI_INFO_FMT(__func__, "Telemetry Exchange Config Tx Port Vlt2TvlSel:");
	IB_LOG_INFINI_INFO_FMT(__func__, "Vlt2TvlSel5 - %d, Vlt2TvlSel4 - %d, Vlt2TvlSel3 - %d, Vlt2TvlSel2 - %d, Vlt2TvlSel1 - %d, Vlt2TvlSel0 - %d",
		teb->Vlt2TvlSel.s.Vlt2TvlSel5,
		teb->Vlt2TvlSel.s.Vlt2TvlSel4,
		teb->Vlt2TvlSel.s.Vlt2TvlSel3,
		teb->Vlt2TvlSel.s.Vlt2TvlSel2,
		teb->Vlt2TvlSel.s.Vlt2TvlSel1,
		teb->Vlt2TvlSel.s.Vlt2TvlSel0);

	IB_LOG_INFINI_INFO_FMT(__func__, "Telemetry Exchange Config Tx Port Vlr2TvlMap:");
	IB_LOG_INFINI_INFO_FMT(__func__, "Vlr7Tvl - %d, Vlr6Tvl - %d, Vlr5Tvl - %d, Vlr4Tvl - %d, Vlr3Tvl - %d, Vlr2Tvl - %d, Vlr1Tvl - %d, Vlr0Tvl - %d",
		teb->Vlr2TvlMap.s.Vlr7Tvl,
		teb->Vlr2TvlMap.s.Vlr6Tvl,
		teb->Vlr2TvlMap.s.Vlr5Tvl,
		teb->Vlr2TvlMap.s.Vlr4Tvl,
		teb->Vlr2TvlMap.s.Vlr3Tvl,
		teb->Vlr2TvlMap.s.Vlr2Tvl,
		teb->Vlr2TvlMap.s.Vlr1Tvl,
		teb->Vlr2TvlMap.s.Vlr0Tvl);
	IB_EXIT(__func__, 0);
}

Status_t sm_convertRangeToProportionalScale(uint32_t *input, int length, uint32_t xmlMinThreshold, uint32_t xmlMaxThreshold,
    uint32_t MinThreshold, uint32_t MaxThreshold, uint32_t *output) {

    if (input == NULL || output == NULL) {
        IB_LOG_ERROR_FMT(__func__, "Input or output threshold array is null");
        return VSTATUS_BAD;
    }

    if (length <= 0) {
        IB_LOG_ERROR_FMT(__func__, "Invalid threshold array length");
        return VSTATUS_BAD;
    }

    if (xmlMinThreshold >= xmlMaxThreshold) {
        IB_LOG_ERROR_FMT(__func__, "Invalid threshold range [%u:%u]",
            xmlMinThreshold, xmlMaxThreshold);
        return VSTATUS_BAD;
    }

    int i;
    float factor = (float)(MaxThreshold - MinThreshold) / (float)(xmlMaxThreshold - xmlMinThreshold);
    for (i = 0; i < length; i++) {
        output[i] = (uint32_t)(factor * input[i]);
    }

    return VSTATUS_OK;
}

Status_t sm_set_port_local_remote_congestion_telemetry_csr(Topology_t * topop, Node_t * nodep, Port_t * pPort,
    STL_SWITCH_CONG_EXG_BLK *ceb)
{
    int i, thresholdCap;
    uint8_t opVl;
    uint32_t processedLcts[MAX_SUPPORTED_LCT_THRESHOLDS_XML];
    uint32_t processedRcts[MAX_SUPPORTED_RCT_THRESHOLDS_XML];
    uint32_t lctRangeMin = 0, lctRangeMax;
    uint32_t rctRangeMin = 0, rctRangeMax = 0;

    ceb->RemoteWeight = sm_config.cong_exchange.remote_weight;
    ceb->u.s.RemoteBias = sm_config.cong_exchange.remote_shift_bias;
    ceb->LocalWeight = sm_config.cong_exchange.local_weight;
    ceb->u.s.LocalBias = sm_config.cong_exchange.local_shift_bias;
    ceb->u.s.UseMaxBias = sm_config.cong_exchange.use_max_bias;
    ceb->u.s.UseMaxTbuf = sm_config.cong_exchange.use_max_tbuf;
    thresholdCap = nodep->switchInfo.CongestionThresholdCap ? nodep->switchInfo.CongestionThresholdCap : STL_NUM_CONG_TABLE_ENTRIES;

    if (thresholdCap != MAX_SUPPORTED_LCT_THRESHOLDS_XML) {
        IB_LOG_ERROR_FMT(__func__, "Invalid Local Congestion Threshold Cap %d for switch %s port %d"FMT_PN".",
                            thresholdCap, sm_nodeDescString(nodep), pPort->index, sm_GetLogPortName(pPort));
        return VSTATUS_BAD;
    }
    if (thresholdCap != MAX_SUPPORTED_RCT_THRESHOLDS_XML) {
        IB_LOG_ERROR_FMT(__func__, "Invalid Remote Congestion Threshold Cap %d for switch %s port %d"FMT_PN".",
                            thresholdCap, sm_nodeDescString(nodep), pPort->index, sm_GetLogPortName(pPort));
        return VSTATUS_BAD;
    }

    // Derive opVl and the per-VL buffer limits used by both the LCT and RCT
    // scaling paths.  rctRangeMax is the maximum per-VL buffer depth visible
    // to the remote congestion threshold hardware; it must be computed here,
    // before either threshold method block, so that the RCT path can use it
    // even when local_cong_thr_method != STL_LINEAR_SCALE.
    STL_BUFFER_CONTROL_TABLE *bct = &pPort->portData->bufCtrlTable;

    opVl = pPort->portData->vl1;

    if (opVl == 0 || opVl > 6) {
        IB_LOG_ERROR_FMT(__func__, "Invalid operational VL count %u for switch %s port %d"FMT_PN".",
                         opVl, sm_nodeDescString(nodep), pPort->index, sm_GetLogPortName(pPort));
        return VSTATUS_BAD;
    }
    lctRangeMax = stl_lct_max_by_op_vl[opVl];

    for (i = 0; i < opVl; i++) {
        uint32_t sharedCap = MIN(bct->VL[i].TxSharedLimit, bct->TxOverallSharedLimit);
        uint32_t vlMax = bct->VL[i].TxDedicatedLimit + sharedCap;
        if (vlMax > rctRangeMax)
            rctRangeMax = vlMax;
    }

    if (sm_config.cong_exchange.local_cong_thr_method == STL_LINEAR_SCALE) {
        if (sm_convertRangeToProportionalScale(sm_config.cong_exchange.lct_threshold, MAX_SUPPORTED_LCT_THRESHOLDS_XML, STL_LCT_THRESHOLD_LOW_XML,
                STL_LCT_THRESHOLD_HIGH_XML, lctRangeMin, lctRangeMax, processedLcts) != VSTATUS_OK) {
            IB_LOG_ERROR_FMT(__func__, "Failed to convert LCTs for switch %s port %d"FMT_PN,
                             sm_nodeDescString(nodep), pPort->index, sm_GetLogPortName(pPort));
            return VSTATUS_BAD;
        }
    } else {
        if (sm_config.cong_exchange.debug) {
            IB_LOG_INFINI_INFO_FMT(__func__, "Switch node %s guid " FMT_U64 " unsupported local cong threshold method",
                                    sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID);
        }
        return VSTATUS_BAD;
    }

    for (i = 0; i < thresholdCap; i++) {
        ceb->LocalThreshold[i].AsReg16 = (uint16_t)MIN(processedLcts[i], 0xFFF);
    }

    if (sm_config.cong_exchange.remote_cong_thr_method == STL_LINEAR_SCALE) {
        if (sm_convertRangeToProportionalScale(sm_config.cong_exchange.rct_threshold, MAX_SUPPORTED_RCT_THRESHOLDS_XML, STL_RCT_THRESHOLD_LOW_XML,
                STL_RCT_THRESHOLD_HIGH_XML, rctRangeMin, rctRangeMax, processedRcts) != VSTATUS_OK) {
            IB_LOG_ERROR_FMT(__func__, "Failed to convert RCTs for switch %s port %d"FMT_PN,
                             sm_nodeDescString(nodep), pPort->index, sm_GetLogPortName(pPort));
            return VSTATUS_BAD;
        }
    } else {
        if (sm_config.cong_exchange.debug) {
            IB_LOG_INFINI_INFO_FMT(__func__, "Switch node %s guid " FMT_U64 " unsupported remote cong threshold method",
                                    sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID);
        }
        return VSTATUS_BAD;
    }

    for (i = 0; i < thresholdCap; i++) {
        ceb->RemoteThreshold[i] = (uint16_t)MIN(processedRcts[i], 0xFFFF);
    }

    // ceb->u.s.DownstreamEnable is not required for MYR. They are not used in the firmware.
    // Reference Revision table A.12 MYR spec.
    // ceb->u.s.DownstreamEnable = sm_config.cong_exchange.downstream_enable;

    ceb->u.s.DownstreamBias = sm_config.cong_exchange.downstream_shift_bias;
    ceb->DownstreamWeight = sm_config.cong_exchange.downstream_weight;
    return VSTATUS_OK;
}

void sm_dump_congestion_exchange_csr(Node_t * nodep, Port_t * pPort, STL_PORTMASK * portmask,
    STL_SWITCH_CONG_EXG_BLK *ceb)
{
    if (!ceb) {
        IB_LOG_INFINI_INFO_FMT(__func__, "Invalid congestion exchange config pointers for node %s port %d"FMT_PN".",
            sm_nodeDescString(nodep), pPort->index, sm_GetLogPortName(pPort));
        return;
    }

    IB_LOG_INFINI_INFO_FMT(__func__, "Port Select Mask:");
    int i = 0;
    for (i = 0; i < STL_MAX_PORTMASK; i++) {
        IB_LOG_INFINI_INFO_FMT(__func__, "  Mask[%d]: 0x%016lx", i, portmask[i]);
    }

    IB_LOG_INFINI_INFO_FMT(__func__, "Downstream port enable:");
    for (i = 0; i < STL_MAX_PORTMASK; i++) {
        IB_LOG_INFINI_INFO_FMT(__func__, "  Mask[%d]: 0x%016lx", i, ceb->DownstreamPortEnable[i]);
    }

    IB_LOG_INFINI_INFO_FMT(__func__, "Weights:");
    IB_LOG_INFINI_INFO_FMT(__func__, "DownstreamWeight - %d, RemoteWeight - %d, LocalWeight-%d.",
        ceb->DownstreamWeight, ceb->RemoteWeight, ceb->LocalWeight);

    IB_LOG_INFINI_INFO_FMT(__func__, "Biases:");
    IB_LOG_INFINI_INFO_FMT(__func__, " DownstreamBias - %s, RemoteBias - %s, LocalBias-%s.",
        ceb->u.s.DownstreamBias ? "Yes": "No",
        ceb->u.s.RemoteBias ? "Yes": "No",
        ceb->u.s.LocalBias ? "Yes": "No");

    IB_LOG_INFINI_INFO_FMT(__func__, " DownstreamEnable - %s, UseMaxBias - %s, UseMaxTbuf-%s.",
        ceb->u.s.DownstreamEnable? "Yes": "No",
        ceb->u.s.UseMaxBias ? "Yes": "No",
        ceb->u.s.UseMaxTbuf ? "Yes": "No");

    IB_LOG_INFINI_INFO_FMT(__func__, "LocalThreshold Values:");
    for (i=0; i < STL_NUM_CONG_TABLE_ENTRIES; i++) {
        IB_LOG_INFINI_INFO_FMT(__func__, " LocalThreshold[%d] - %d", i, ceb->LocalThreshold[i].s.Entry);
    }

    IB_LOG_INFINI_INFO_FMT(__func__, "RemoteThreshold Values:");
    for (i=0; i < STL_NUM_CONG_TABLE_ENTRIES; i++) {
        IB_LOG_INFINI_INFO_FMT(__func__, " RemoteThreshold[%d] - %d", i, ceb->RemoteThreshold[i]);
    }

}

