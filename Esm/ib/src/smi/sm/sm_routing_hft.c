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

cl_qmap_t *sm_HftGuidSwitchMap = NULL;	// Sorted switch guid tree of all switches

/* Compress the mask and return number of significant bits */
static inline int CompressMask(uint32_t* mask, uint32_t oportSelectMask) {
	uint32_t	newMask=0;
	int			i, bits=0;

	for (i=31; i>=0; i--) {
		if (oportSelectMask & (1<< i)) {
			newMask = newMask<<1 | ((*mask & (1 << i)) ? 1 : 0);
			bits++;
		}
	}

	*mask = newMask;
	return bits;
}

/* Setup table select entries for given constructs */
Status_t
VerifyTableSelects(Node_t* switchp, HFT_SELECT_DATA* oportSelectMask, STL_HFT_SELECT *selects, int selectCount)
{
	STL_HFT_SELECT* sel = NULL;
	uint32_t	tmp = 0;
	uint32_t	anyMask = 0;
	uint32_t	selectMask = 0;
	uint32_t	selectCompare = 0;
	uint32_t	oportMask = 0;
	uint16_t	*addrs = NULL;
	int			curAddrsSize = 0;
	int			numEntries = 1;
	int			newEntries;
	int			i, s, b, numBits, tableSize = 1;
	uint16_t	*selectTable;
	static int	curPass=0;
	static int	firstPass=1;
	uint16_t	regValue = 0;

	if (curPass < topology_passcount) {
		// log tables only on first switch in this pass
		curPass = topology_passcount;
		firstPass = 1;
	}

	oportMask = oportSelectMask->AsReg32;

	if (sm_config.sm_debug_hft && firstPass)
		IB_LOG_INFINI_INFO_FMT(__func__,"oportSelectMask 0x%x 0x%x 0x%x 0x%x 0x%x",
			oportSelectMask->s.RC, oportSelectMask->s.VLLevel, oportSelectMask->s.AtTarget,
			oportSelectMask->s.XBit0, oportSelectMask->s.XBit1);


	// Get number of bits in use
	numBits = CompressMask(&anyMask, oportMask);
	tableSize = 1 << numBits;

	if (vs_pool_alloc(&sm_pool, sizeof(uint16_t)*tableSize, (void *) &selectTable) != VSTATUS_OK)
		return VSTATUS_BAD;

	for (i=0; i<tableSize; i++)
		selectTable[i] = 0xfff;

	for (s=0; s<selectCount; s++) {
		sel = &selects[s];

		if ((sel->Mask.AsReg32 | oportSelectMask->AsReg32) ^ oportSelectMask->AsReg32) {

			IB_LOG_ERROR_FMT(__func__,"Select mask outside of oport select mask");
			(void) vs_pool_free(&sm_pool, selectTable);
			return VSTATUS_BAD;
		}

		if ((sel->Compare.AsReg32 | sel->Mask.AsReg32) ^ sel->Mask.AsReg32) {
			IB_LOG_ERROR_FMT(__func__,"Select compare outside of select mask");
			(void) vs_pool_free(&sm_pool, selectTable);
			return VSTATUS_BAD;
		}
		regValue = (sel->Override << 14) | (sel->ScExt << 12) | sel->Action;

		selectMask = sel->Mask.AsReg32;
		selectCompare = sel->Compare.AsReg32;

		anyMask = selectMask ^ oportMask;

		int addrsRequired = 1 << CompressMask(&tmp, anyMask);
		if (curAddrsSize < addrsRequired) {
			if (addrs)
				(void) vs_pool_free(&sm_pool, addrs);

			if (vs_pool_alloc(&sm_pool, sizeof(uint16_t) * addrsRequired, (void *) &addrs) != VSTATUS_OK) {
				(void) vs_pool_free(&sm_pool, selectTable);
				return VSTATUS_BAD;
			}
			curAddrsSize = addrsRequired;
		}
		memset(addrs, 0, sizeof(uint16_t)*curAddrsSize);

		numEntries = 1;

		if (sm_config.sm_debug_hft && firstPass)
			IB_LOG_INFINI_INFO_FMT(__func__,"Mask 0x%x 0x%x 0%x 0x%x 0x%x Compare 0x%x 0x%x 0x%x 0x%x 0x%x",
				sel->Mask.s.RC, sel->Mask.s.VLLevel, sel->Mask.s.AtTarget, sel->Mask.s.XBit0, sel->Mask.s.XBit1,
				sel->Compare.s.RC, sel->Compare.s.VLLevel, sel->Compare.s.AtTarget, sel->Compare.s.XBit0, sel->Compare.s.XBit1);

		CompressMask(&anyMask, oportMask);
		numBits = CompressMask(&selectCompare, oportMask);

		for (b=numBits-1; b>=0; b--) {
			if (anyMask & (1<<b)) {
				newEntries = numEntries * 2;
				memcpy (&addrs[numEntries], addrs, numEntries*sizeof(uint16_t));
				for (i=0; i<newEntries; i++) {
					if (i < numEntries)
						addrs[i] = addrs[i] << 1;
					else
						addrs[i] = (addrs[i] << 1) | 1;
				}
				numEntries = newEntries;
				continue;
			}

			for (i=0; i<numEntries; i++) {
				addrs[i] = (addrs[i] << 1) | (selectCompare & (1<<b) ? 1 : 0);
			}
		}

		if (sm_config.sm_debug_hft && firstPass)
			IB_LOG_INFINI_INFO_FMT(__func__,"Select %d: addrsRequired %d numEntries %d", s, addrsRequired, numEntries);

		for (i=0; i<numEntries; i++) {
			//IB_LOG_WARN_FMT(__func__,"Addr 0x%x val 0x%x", addrs[i], regValue);

			if (selectTable[addrs[i]] != 0xfff) {
				IB_LOG_ERROR_FMT(__func__,"Duplicate entry %d Address 0x%x Mask 0x%x 0x%x 0%x 0x%x 0x%x Compare 0x%x 0x%x 0x%x 0x%x 0x%x", s, addrs[i],
					sel->Mask.s.RC, sel->Mask.s.VLLevel, sel->Mask.s.AtTarget, sel->Mask.s.XBit0, sel->Mask.s.XBit1,
					sel->Compare.s.RC, sel->Compare.s.VLLevel, sel->Compare.s.AtTarget, sel->Compare.s.XBit0, sel->Compare.s.XBit1);
				(void) vs_pool_free(&sm_pool, selectTable);
				(void) vs_pool_free(&sm_pool, addrs);
				return VSTATUS_BAD;
			}

			selectTable[addrs[i]] = regValue;
		}
	}

	if (sm_config.sm_debug_hft && firstPass) {
		for (i=0; i<tableSize; i=i+4) {
			IB_LOG_INFINI_INFO_FMT(__func__,"Select(%d-%d): selectTable 0x%04x 0x%04x 0x%04x 0x%04x", i, i+3,
				selectTable[i], selectTable[i+1], selectTable[i+2], selectTable[i+3]);
		}
		firstPass=0;
	}

	if (addrs)
		(void) vs_pool_free(&sm_pool, addrs);

	(void) vs_pool_free(&sm_pool, selectTable);

	return VSTATUS_OK;
}

/* Setup select tables */
Status_t
init_hft_selects(Topology_t * topop, Node_t* switchp)
{
	Status_t		s = VSTATUS_OK;
	STL_HFT_DATA	*hft;
	HFT_SELECT_DATA	oportSelectMask;
	int 			i, numEntries = 0;

	if (switchp->hft[STL_HFT_SELECT_DATA]) {
		if (sm_config.sm_debug_hft)
			IB_LOG_INFINI_INFO_FMT(__func__, "Select HFT already cached for switch %s",
				switchp->nodeDesc.NodeString);
		hft = switchp->hft[STL_HFT_SELECT_DATA];
		(void) vs_pool_free(&sm_pool, hft->Hft.HftPtr);
		(void) vs_pool_free(&sm_pool, hft);
		switchp->hft[STL_HFT_SELECT_DATA] = NULL;
	}

	s = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *) &hft);
	if (s!= VSTATUS_OK) return s;
	memset(hft, 0, sizeof(STL_HFT_DATA));

	hft->next = switchp->hft[STL_HFT_SELECT_DATA];
	switchp->hft[STL_HFT_SELECT_DATA] = hft;
	hft->TableType = STL_HFT_SELECT_DATA;

	// Applies to all ports
	for (i=0; i<=switchp->nodeInfo.NumPorts; i++)
		StlAddPortToPortMask(hft->Ports, i);

	topop->routingModule->funcs.get_hierarchical_selects(sm_topop, switchp, &oportSelectMask, &numEntries, &hft->Hft.Select);
	if (numEntries == 0) {
		return VSTATUS_BAD;
	}

	hft->TableSize = numEntries;

	if (sm_config.sm_debug_hft)
		return (VerifyTableSelects(switchp, &oportSelectMask, hft->Hft.HftPtr, hft->TableSize) != VSTATUS_OK);

	return VSTATUS_OK;
}

static inline
STL_HFT_DATA* getHierTable(Node_t *switchp, uint8_t port, int section)
{
	STL_HFT_DATA *hft;
	for (hft=switchp->hft[section]; hft; hft=hft->next) {
		if (StlIsPortInPortMask(hft->Ports, port))
			return hft;
	}
	return NULL;
}

static inline
STL_HFT_DATA* getHierRouteTable(Node_t *switchp, uint8_t port, uint8_t table)
{
	STL_HFT_DATA *hft;
	for (hft=switchp->hft[STL_HFT_ROUTE_DATA]; hft; hft=hft->next) {
		if (hft->TableNum != table) continue;
		if (StlIsPortInPortMask(hft->Ports, port))
			return hft;
	}
	return NULL;
}

static inline
int tableAction(uint16_t action, int *table)
{
	if (action > HFT_SEL_MAX) {
		int num=0;
		int i;
		for (i=0; i<4; i++) {
			int t = action & (7 << (i*3));
			if (num == 0) {
				table[num] = t;
				if (table[num] != 7)
					num++;
			} else if (table[0] != t && t != 7) {
				table[1] = t;
				return 2;
			}
		}
		return num;

	} else {
		switch(action) {
		case HFT_SEL_1MIN_TBL0:
		case HFT_SEL_1NMIN_TBL0:
		case HFT_SEL_2MIN_TBL0:
		case HFT_SEL_2NMIN_TBL0:
			table[0] = 0;
			return 1;

		case HFT_SEL_1MIN_TBL1:
		case HFT_SEL_1NMIN_TBL1:
		case HFT_SEL_2MIN_TBL1:
		case HFT_SEL_2NMIN_TBL1:
			table[0] = 1;
			return 1;

		case HFT_SEL_1MIN_TBL2:
		case HFT_SEL_1NMIN_TBL2:
		case HFT_SEL_2MIN_TBL2:
		case HFT_SEL_2NMIN_TBL2:
			table[0] = 2;
			return 1;

		case HFT_SEL_1MIN_TBL3:
		case HFT_SEL_1NMIN_TBL3:
		case HFT_SEL_2MIN_TBL3:
		case HFT_SEL_2NMIN_TBL3:
			table[0] = 3;
			return 1;

		case HFT_SEL_1MIN_TBL4:
		case HFT_SEL_1NMIN_TBL4:
		case HFT_SEL_2MIN_TBL4:
		case HFT_SEL_2NMIN_TBL4:
			table[0] = 4;
			return 1;

		case HFT_SEL_1MIN_TBL5:
		case HFT_SEL_1NMIN_TBL5:
		case HFT_SEL_2MIN_TBL5:
		case HFT_SEL_2NMIN_TBL5:
			table[0] = 5;
			return 1;

		case HFT_SEL_2NMIN_TBL0_1:
		case HFT_SEL_2NMIN_TBL1_0:
		case HFT_SEL_2MIN0_1NMIN1_1:
		case HFT_SEL_2MIN0_1NMIN0_1:
		case HFT_SEL_2MIN0_2NMIN1:
			table[0] = 0;
			table[1] = 1;
			return 2;

		case HFT_SEL_2NMIN_TBL2_1:
		case HFT_SEL_2NMIN_TBL1_2:
		case HFT_SEL_2MIN2_1NMIN1_1:
		case HFT_SEL_2MIN2_1NMIN0_1:
		case HFT_SEL_2MIN2_2NMIN1:
		case HFT_SEL_2MIN1_2NMIN2:
			table[0] = 1;
			table[1] = 2;
			return 2;

		case HFT_SEL_2NMIN_TBL4_1:
		case HFT_SEL_2NMIN_TBL1_4:
		case HFT_SEL_2MIN4_1NMIN1_1:
		case HFT_SEL_2MIN4_1NMIN0_1:
		case HFT_SEL_2MIN4_2NMIN1:
			table[0] = 1;
			table[1] = 4;
			return 2;

		case HFT_SEL_2MIN2_2NMIN3:
			table[0] = 2;
			table[1] = 3;
			return 2;

		case HFT_SEL_2MIN4_2NMIN5:
			table[0] = 4;
			table[1] = 5;
			return 2;

		case HFT_SEL_2MIN4_2NMIN3:
			table[0] = 3;
			table[1] = 4;
			return 2;

		case HFT_SEL_2MIN1_2NMIN3:
			table[0] = 1;
			table[1] = 3;
			return 2;
		default:
			break;
		}
	}
	return 0;
}

static inline int
oportMatch(HFT_SELECT_DATA* mask, HFT_SELECT_DATA* compare, HFT_SELECT_DATA* val)
{
	return ((mask->AsReg32 & val->AsReg32) == compare->AsReg32) ? 1 : 0;
}

static inline
int selectRoute(Node_t *switchp, uint8_t port, int rc, int vl, uint8_t *atTarget, OPORT *oport,
				int overrideValid, uint8_t overrideRoute, uint8_t overrideMode)
{
	STL_HFT_DATA	*selectHft;
	STL_HFT_DATA	*controlHft;
	HFT_SELECT_DATA	inUseMask;
	int				i, table;

	// Lookup the HFT Control table being used by this port
	controlHft = getHierTable(switchp, port, STL_HFT_CONTROL_DATA);
	if (!controlHft) return 0xff;

	// For mgmt traffic, assume RC=0
	inUseMask.AsReg32 = 0;
	inUseMask.s.VLLevel = controlHft->Hft.Control->VLLevel[vl];
	inUseMask.s.RC = rc;

	for (table=0; table< switchp->switchInfo.HierarchicalRouteTableCap; table++) {
		inUseMask.s.AtTarget |= (atTarget[table] ? (1<<table) : 0);
		inUseMask.s.XBit0 |= (oport[table].s.Xbit ? (1<<table) : 0);
	}

	// Lookup the HFT Select table being used by this port
	selectHft = getHierTable(switchp, port, STL_HFT_SELECT_DATA);
	if (!selectHft) return 0xff;

	for (i=0; i<=controlHft->Hft.Control->SelectTop; i++) {
		if (oportMatch(&selectHft->Hft.Select[i].Mask,
					   &selectHft->Hft.Select[i].Compare,
					   &inUseMask)) {

			// If select indicates match on replace mode was found, use the override.
			if (overrideValid &&
				((overrideMode == HFT_OVERRIDE_REPLACE_ANY &&
					(selectHft->Hft.Select[i].Override & STL_OVERRIDE_MINIMAL ||
					 selectHft->Hft.Select[i].Override & STL_OVERRIDE_NON_MINIMAL)) ||
				 (overrideMode == HFT_OVERRIDE_REPLACE_MIN &&
					(selectHft->Hft.Select[i].Override & STL_OVERRIDE_MINIMAL)) ||
				 (overrideMode == HFT_OVERRIDE_REPLACE_NMIN &&
					(selectHft->Hft.Select[i].Override & STL_OVERRIDE_NON_MINIMAL))))
				return overrideRoute;

			int route = 0xff;
			int table[2] = {0};
			int numTables = tableAction(selectHft->Hft.Select[i].Action, table);
			if (numTables == 0)
				return 0xff;

			if (numTables == 1) {
				route = oport[table[0]].s.PortNum;
			} else {
				// pick a table at random
				int t= rand() & 1;
				route = oport[table[t]].s.PortNum;

				if (route == 0x7f) {
					route = (t==0) ? oport[table[1]].s.PortNum : oport[table[0]].s.PortNum;
				}
			}
			return (route == 0x7f ? 0xff : route);
		}
	}

	return 0xff;
}

static inline
OPORT lookupRoute(Node_t *switchp, int port, int rc, STL_LID dlid, int tableNum, STL_HFT_TBL_CONTROL *tcp)
{
	STL_HFT_DATA *routeHft;
	unsigned row, oport, oport2, oport2Mask;
	unsigned blk, rowInBlk;
	unsigned i, mod=1;
	OPORT route;

	// init to "no route"
	route.AsReg8 = 0x7f;

	routeHft  = getHierRouteTable(switchp, port, tableNum);
	if (!routeHft)
		return route;

	// Get row in route table using table select
	row = (rc & STL_RC_ADAPTIVE_BIT ?
			(tcp->TableSelectAdaptive.DSelect1.s.ShiftLeft ?
				((tcp->TableSelectAdaptive.DSelect1.Mask & dlid) << tcp->TableSelectAdaptive.DSelect1.Shift) :
				((tcp->TableSelectAdaptive.DSelect1.Mask & dlid) >> tcp->TableSelectAdaptive.DSelect1.Shift)) :
			(tcp->TableSelect.DSelect1.s.ShiftLeft ?
				((tcp->TableSelect.DSelect1.Mask & dlid) << tcp->TableSelect.DSelect1.Shift) :
				((tcp->TableSelect.DSelect1.Mask & dlid) >> tcp->TableSelect.DSelect1.Shift)));

	row |= (rc & STL_RC_ADAPTIVE_BIT ?
			(tcp->TableSelectAdaptive.DSelect2.s.ShiftLeft ?
				((tcp->TableSelectAdaptive.DSelect2.Mask & dlid) << tcp->TableSelectAdaptive.DSelect2.Shift) :
				((tcp->TableSelectAdaptive.DSelect2.Mask & dlid) >> tcp->TableSelectAdaptive.DSelect2.Shift)) :
			(tcp->TableSelect.DSelect2.s.ShiftLeft ?
				((tcp->TableSelect.DSelect2.Mask & dlid) << tcp->TableSelect.DSelect2.Shift) :
				((tcp->TableSelect.DSelect2.Mask & dlid) >> tcp->TableSelect.DSelect2.Shift)));

	// TBD: use hash instead of rand
	row |= (rc & STL_RC_ADAPTIVE_BIT ?
			(tcp->TableSelectAdaptive.HashRand.s.ShiftLeft ?
				((tcp->TableSelectAdaptive.HashRand.Mask & rand()) << tcp->TableSelectAdaptive.HashRand.Shift) :
				((tcp->TableSelectAdaptive.HashRand.Mask & rand()) >> tcp->TableSelectAdaptive.HashRand.Shift)) :
			(tcp->TableSelect.HashRand.s.ShiftLeft ?
				((tcp->TableSelect.HashRand.Mask & rand()) << tcp->TableSelect.HashRand.Shift) :
				((tcp->TableSelect.HashRand.Mask & rand()) >> tcp->TableSelect.HashRand.Shift)));

	if (row > tcp->FDBTop)
		return route;

	// Find block containing the row
	blk = row/MAX_HFT_ADDRS_PER_BLOCK;
	rowInBlk = row%MAX_HFT_ADDRS_PER_BLOCK;

	if (tcp->OportSelect.DSelect2.Mask ||
		tcp->OportSelectAdaptive.DSelect2.Mask ||
		tcp->OportSelect.HashRand.Mask ||
		tcp->OportSelectAdaptive.HashRand.Mask) {
		// use mod if indicated in oport select
		if (tcp->FDBEntrySize == FDB_ENTRY_NONE) {
			mod = 0;
			for (i=0; i<8; i++) {
				if (routeHft->Hft.Routes[blk].Oports[(rowInBlk*8)+i].s.PortNum == 0x7f)
					break;
				mod = i;
			}
		} else {
			for (i=0; i<tcp->FDBEntrySize-1; i++)
				mod*=2;
			mod -= 1;
		}
	}

	// Get the oport within the row using the OportSelect
	oport = (rc & STL_RC_ADAPTIVE_BIT ?
				(tcp->OportSelectAdaptive.DSelect1.s.ShiftLeft ?
					((tcp->OportSelectAdaptive.DSelect1.Mask & dlid) << tcp->OportSelectAdaptive.DSelect1.Shift) :
					((tcp->OportSelectAdaptive.DSelect1.Mask & dlid) >> tcp->OportSelectAdaptive.DSelect1.Shift)) :
				(tcp->OportSelect.DSelect1.s.ShiftLeft ?
					((tcp->OportSelect.DSelect1.Mask & dlid) << tcp->OportSelect.DSelect1.Shift) :
					((tcp->OportSelect.DSelect1.Mask & dlid) >> tcp->OportSelect.DSelect1.Shift)));

	oport2 = (rc & STL_RC_ADAPTIVE_BIT ?
				(tcp->OportSelectAdaptive.DSelect2.s.ShiftLeft ?
					((tcp->OportSelectAdaptive.DSelect2.Mask & dlid) << tcp->OportSelectAdaptive.DSelect2.Shift) :
					((tcp->OportSelectAdaptive.DSelect2.Mask & dlid) >> tcp->OportSelectAdaptive.DSelect2.Shift)) :
				(tcp->OportSelect.DSelect2.s.ShiftLeft ?
					((tcp->OportSelect.DSelect2.Mask & dlid) << tcp->OportSelect.DSelect2.Shift) :
					((tcp->OportSelect.DSelect2.Mask & dlid) >> tcp->OportSelect.DSelect2.Shift)));

	oport2 |= (rc & STL_RC_ADAPTIVE_BIT ?
				(tcp->OportSelectAdaptive.HashRand.s.ShiftLeft ?
					((tcp->OportSelectAdaptive.HashRand.Mask & rand()) << tcp->OportSelectAdaptive.HashRand.Shift) :
					((tcp->OportSelectAdaptive.HashRand.Mask & rand()) >> tcp->OportSelectAdaptive.HashRand.Shift)) :
				(tcp->OportSelect.HashRand.s.ShiftLeft ?
					((tcp->OportSelect.HashRand.Mask & rand()) << tcp->OportSelect.HashRand.Shift) :
					((tcp->OportSelect.HashRand.Mask & rand()) >> tcp->OportSelect.HashRand.Shift)));

	// Only returning 1 route, no congestion checks available
	oport2 %= (mod+1);
	oport2Mask = (rc & STL_RC_ADAPTIVE_BIT ?
					~(tcp->OportSelectAdaptive.DSelect1.Mask >> tcp->OportSelectAdaptive.DSelect1.Shift) :
					~(tcp->OportSelect.DSelect1.Mask >> tcp->OportSelect.DSelect1.Shift));

	oport |= (oport2 & oport2Mask);

	// Lookup the route
	route = routeHft->Hft.Routes[blk].Oports[(rowInBlk*8)+oport];

	return route;
}

static int
getOverride(Node_t *switchp, uint8_t port, STL_LID dlid, uint8_t sc, uint8_t rc, uint8_t *route, uint8_t *mode)
{
	int				i;
	STL_HFT_DATA	*hft = NULL;
	int selection = (switchp->switchInfo.CapabilityMask.s.IsBcamOverrideSupported) ? STL_HFT_BCAM_OVERRIDE_DATA : STL_HFT_OVERRIDE_DATA;

	// Check if override table is in use
	if (!switchp->hft[STL_HFT_CONTROL_DATA] ||
		!switchp->hft[STL_HFT_CONTROL_DATA]->Hft.Control->s.IsOverrideEnabled)
		return 0;

	// Lookup override table associated with this port
	if ((hft = getHierTable(switchp, port, selection)) == NULL)
		return 0;

	if (selection == STL_HFT_BCAM_OVERRIDE_DATA) {
		for (i=switchp->switchInfo.HierarchicalOverrideCap-1; i>= 0; i--) {
			// Is entry valid?
			if (!hft->Hft.Overrides[i].s.Valid) continue;

			// Does entry match?
			if ((sc & hft->BcamOverridesMask.u.s.SC) &&
				(rc & hft->BcamOverridesMask.u.s.RC) &&
				(dlid & hft->BcamOverridesMask.DLID)) {

				if (hft->Hft.BcamOverrides[i].Mode == HFT_OVERRIDE_REPLACE_NONE ||
					hft->Hft.BcamOverrides[i].Mode > HFT_OVERRIDE_MODE_MAX) {
					return 0;
				}
				// TBD: add variation
				*route = hft->Hft.BcamOverrides[i].RouteData.Oports[0].s.PortNum;
				*mode = hft->Hft.BcamOverrides[i].Mode;
				return 1;
			}
		}
	} else {
		for (i=switchp->switchInfo.HierarchicalOverrideCap-1; i>= 0; i--) {
			// Is entry valid?
			if (!hft->Hft.Overrides[i].s.Valid) continue;

			// Does entry match?
			if ((sc & hft->Hft.Overrides[i].Mask.u.s.SC) == hft->Hft.Overrides[i].Compare.u.s.SC &&
				(rc & hft->Hft.Overrides[i].Mask.u.s.RC) == hft->Hft.Overrides[i].Compare.u.s.RC &&
				(dlid & hft->Hft.Overrides[i].Mask.DLID) == hft->Hft.Overrides[i].Compare.DLID) {

				if (hft->Hft.Overrides[i].Mode == HFT_OVERRIDE_REPLACE_NONE ||
					hft->Hft.Overrides[i].Mode > HFT_OVERRIDE_MODE_MAX) {
					return 0;
				}
				// TBD: add variation
				*route = hft->Hft.Overrides[i].RouteData.Oports[0].s.PortNum;
				*mode = hft->Hft.Overrides[i].Mode;
				return 1;
			}
		}
	}

	return 0;
}

int
sm_get_hft_route(Topology_t *topop, Node_t *switchp, uint8_t inport, uint8_t sc, uint8_t rc, STL_LID dlid) {

	STL_HFT_DATA	*hft;
	OPORT			route[8];
	uint8_t			atTarget[8] = {0};
	uint8_t			overrideRoute = 0xff;
	uint8_t			overrideMode = 0;
	int				i, overrideValid = 0;

	if (dlid > switchp->switchInfo.LinearFDBTop)
		return 0xff;

	// Lookup HFT route for hierarchical mode
	if (switchp->switchInfo.RoutingMode.Enabled != STL_ROUTE_HIERARCHICAL || !switchp->hft)
		return 0xff;

	// Check for override entry
	// If override found, other table must allow a replace.
	overrideValid =  getOverride(switchp, inport, dlid, sc, rc, &overrideRoute, &overrideMode);

	for (i=0; i<8; i++)
		route[i].AsReg8 = 0;


	for (hft=switchp->hft[STL_HFT_TABLE_CONTROL_DATA]; hft; hft=hft->next) {
		if (!StlIsPortInPortMask(hft->Ports, inport)) continue;

		// Get AtTarget match if in use on this table.
		if (hft->Hft.TableControl->AtTargetMask)
			atTarget[hft->TableNum] = ((hft->Hft.TableControl->AtTargetMask & dlid) == hft->Hft.TableControl->AtTargetCompare);

		// Lookup the route for the given table
		route[hft->TableNum] = lookupRoute(switchp, inport, rc, dlid, hft->TableNum, hft->Hft.TableControl);
	}

	// Select the route from the options using oport select info
	// TBD: fix VL
	return selectRoute(switchp, inport, rc, 0, atTarget, route, overrideValid, overrideRoute, overrideMode);
}

static int
setupLftTableSelectSdr(STL_HFT_SELECT **hftSelects, int fineGrained) {

	STL_HFT_SELECT *sel;
	int numEntries = fineGrained ? 12 : 6;

	if (vs_pool_alloc(&sm_pool, sizeof(STL_HFT_SELECT)*numEntries, (void *) &sel) != VSTATUS_OK)
		return 0;

	memset(sel, 0, sizeof(STL_HFT_SELECT)*numEntries);

	*hftSelects = sel;

	// LFT MODE 1 (Legacy Mode) and LFT MODE 2 (unified SDR and FGAR support)
	// RC 0xx AT0
	sel[0].Compare.s.AtTarget	= (1<<0);				// AT0 being set
	sel[0].Mask.s.AtTarget		= 0x3f;					// default mask AtTarget
	sel[0].Action			= HFT_SEL_1MIN_TBL0;			// equivalent to action code a1

	// RC 0xx AT1
	sel[1].Compare.s.AtTarget	= (1<<1);				// AT1 being set
	sel[1].Mask.s.AtTarget		= 0x3f;					// default mask AtTarget
	sel[1].Action			= HFT_SEL_1MIN_TBL1;			// equivalent to action code a2

	// RC 0xx AT2
	sel[2].Compare.s.AtTarget	= (1<<2);				// AT2 being set
	sel[2].Mask.s.AtTarget		= 0x3f;					// default mask AtTarget
	sel[2].Action			= HFT_SEL_1MIN_TBL2;			// equivalent to action code a3

	// RC 0xx AT3
	sel[3].Compare.s.AtTarget	= (1<<3);				// AT3 being set
	sel[3].Mask.s.AtTarget		= 0x3f;					// default mask AtTarget
	sel[3].Action			= HFT_SEL_1MIN_TBL3;			// equivalent to action code a4

	// RC 0xx AT4
	sel[4].Compare.s.AtTarget	= (1<<4);				// AT4 being set
	sel[4].Mask.s.AtTarget		= 0x3f;					// default mask AtTarget
	sel[4].Action			= HFT_SEL_1MIN_TBL4;			// equivalent to action code a5

	// RC 0xx AT5
	sel[5].Compare.s.AtTarget	= (1<<5);				// AT5 being set
	sel[5].Mask.s.AtTarget		= 0x3f;					// default mask AtTarget
	sel[5].Action			= HFT_SEL_1MIN_TBL5;			// equivalent to action code a6

	// return top
	if (!fineGrained) {
		return numEntries-1;
	}

	sel[0].Mask.s.RC		= 0x4;					// Mask for RC
	sel[0].Compare.s.RC		= 0;					// RC being set

	sel[1].Mask.s.RC		= 0x4;					// Mask for RC
	sel[1].Compare.s.RC		= 0;					// RC being set

	sel[2].Mask.s.RC		= 0x4;					// Mask for RC
	sel[2].Compare.s.RC		= 0;					// RC being set

	sel[3].Mask.s.RC		= 0x4;					// Mask for RC
	sel[3].Compare.s.RC		= 0;					// RC being set

	sel[4].Mask.s.RC		= 0x4;					// Mask for RC
	sel[4].Compare.s.RC		= 0;					// RC being set

	sel[5].Mask.s.RC		= 0x4;					// Mask for RC
	sel[5].Compare.s.RC		= 0;					// RC being set

	// RC 1xx AT0
	sel[6].Mask.s.RC		= 0x4;					// Mask for RC
	sel[6].Compare.s.RC		= 0x4;					// RC being set
	sel[6].Compare.s.AtTarget	= (1<<0);				// AT0 being set
	sel[6].Mask.s.AtTarget		= 0x3f;					// default mask AtTarget
	sel[6].Action			= HFT_SEL_2MIN_TBL0;			// equivalent to action code c13

	// RC 1xx AT1
	sel[7].Mask.s.RC		= 0x4;					// Mask for RC
	sel[7].Compare.s.RC		= 0x4;					// RC being set
	sel[7].Compare.s.AtTarget	= (1<<1);				// AT1 being set
	sel[7].Mask.s.AtTarget		= 0x3f;					// default mask AtTarget
	sel[7].Action			= HFT_SEL_2MIN_TBL1;			// equivalent to action code c14

	// RC 1xx AT2
	sel[8].Mask.s.RC		= 0x4;					// Mask for RC
	sel[8].Compare.s.RC		= 0x4;					// RC being set
	sel[8].Compare.s.AtTarget	= (1<<2);				// AT2 being set
	sel[8].Mask.s.AtTarget		= 0x3f;					// default mask AtTarget
	sel[8].Action			= HFT_SEL_2MIN_TBL2;			// equivalent to action code c15
	
	// RC 1xx AT3
	sel[9].Mask.s.RC		= 0x4;					// Mask for RC
	sel[9].Compare.s.RC		= 0x4;					// RC being set
	sel[9].Compare.s.AtTarget	= (1<<3);				// AT3 being set
	sel[9].Mask.s.AtTarget		= 0x3f;					// default mask AtTarget
	sel[9].Action			= HFT_SEL_2MIN_TBL3;			// equivalent to action code c16

	// RC 1xx AT4
	sel[10].Mask.s.RC		= 0x4;					// Mask for RC
	sel[10].Compare.s.RC		= 0x4;					// RC being set
	sel[10].Compare.s.AtTarget	= (1<<4);				// AT4 being set
	sel[10].Mask.s.AtTarget		= 0x3f;					// default mask AtTarget
	sel[10].Action			= HFT_SEL_2MIN_TBL4;			// equivalent to action code c17

	// RC 1xx AT5
	sel[11].Mask.s.RC		= 0x4;					// Mask for RC
	sel[11].Compare.s.RC		= 0x4;					// RC being set
	sel[11].Compare.s.AtTarget	= (1<<5);				// AT5 being set
	sel[11].Mask.s.AtTarget		= 0x3f;					// default mask AtTarget
	sel[11].Action			= HFT_SEL_2MIN_TBL5;			// equivalent to action code c18

	// LFT MODE 3 (separate FGAR URT, which is more akin to APR LFT FGAR) may be added at a future date if needed
	
	// return top
	return numEntries-1;
}

Status_t
sm_write_lft_sdr_fgar_control(Topology_t * topop, Node_t *switchp)
{
	Status_t status = VSTATUS_OK;
	Port_t* swportp;
	SmpAddr_t addr;
	STL_PORTMASK				portMask[STL_MAX_PORTMASK] = {0};
	STL_HFT_TBL_CONTROL			hftTableControl;
	STL_HFT_DATA				*hftControlData=NULL, *hftSelectData=NULL, *hftTableControlData=NULL, *hftp = NULL;
	int i;
	int fineGrained = sm_IsLftFgarEnable(switchp);

	if (sm_config.sm_debug_hft)
		IB_LOG_INFINI_INFO_FMT(__func__,"Switch %s FineGrained %d", sm_nodeDescString(switchp), fineGrained);

	memset(&hftTableControl, 0, sizeof(STL_HFT_TBL_CONTROL));

	swportp = sm_get_port(switchp, 0);
	if (!sm_valid_port(swportp)) {
		IB_LOG_ERROR_FMT(__func__, "Failed to setup Hierarchical Forwarding "
				"Table on switch %s, node guid "
				FMT_U64 ", index %d, with rc 0x%.8X",
				sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID, switchp->index, status);
		return VSTATUS_BAD;
	}

	// Free existing data
	if (switchp->hft[STL_HFT_SELECT_DATA]) {
		hftp = switchp->hft[STL_HFT_SELECT_DATA];
		vs_pool_free(&sm_pool, hftp->Hft.HftPtr);
		vs_pool_free(&sm_pool, hftp);
		switchp->hft[STL_HFT_SELECT_DATA] = NULL;
	}
	if (switchp->hft[STL_HFT_CONTROL_DATA]) {
		hftp = switchp->hft[STL_HFT_CONTROL_DATA];
		vs_pool_free(&sm_pool, hftp->Hft.HftPtr);
		vs_pool_free(&sm_pool, hftp);
		switchp->hft[STL_HFT_CONTROL_DATA] = NULL;
	}
	if (switchp->hft[STL_HFT_TABLE_CONTROL_DATA]) {
		hftp = switchp->hft[STL_HFT_TABLE_CONTROL_DATA];
		while (hftp) {
			switchp->hft[STL_HFT_TABLE_CONTROL_DATA] = hftp->next;
			vs_pool_free(&sm_pool, hftp->Hft.HftPtr);
			vs_pool_free(&sm_pool, hftp);
			hftp = switchp->hft[STL_HFT_TABLE_CONTROL_DATA];
		}
		switchp->hft[STL_HFT_TABLE_CONTROL_DATA] = NULL;
	}

	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *)&hftControlData);
	if (status != VSTATUS_OK) {
		IB_LOG_ERROR_FMT(__func__, "Failed to allocate memory for HFT Control "
			"table on switch %s, node guid " FMT_U64 ", with rc 0x%.8X",
			sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID, status);
		goto fail;
	}
	memset(hftControlData, 0, sizeof(STL_HFT_DATA));
	status = vs_pool_alloc(&sm_pool, sizeof(STL_HIERARCHICAL_CONTROL), &hftControlData->Hft.HftPtr);
	if (status != VSTATUS_OK) {
		IB_LOG_ERROR_FMT(__func__, "Failed to allocate memory for HFT Control "
			"table on switch %s, node guid " FMT_U64 ", with rc 0x%.8X",
			sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID, status);
		goto fail;
	}
	memset(hftControlData->Hft.HftPtr, 0, sizeof(STL_HIERARCHICAL_CONTROL));
	hftControlData->TableType = STL_HFT_CONTROL_DATA;
	status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *)&hftSelectData);
	if (status != VSTATUS_OK) {
		IB_LOG_ERROR_FMT(__func__, "Failed to allocate memory for HFT Select "
			"table on switch %s, node guid " FMT_U64 ", with rc 0x%.8X",
			sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID, status);
		goto fail;
	}
	memset(hftSelectData, 0, sizeof(STL_HFT_DATA));
	hftSelectData->TableType = STL_HFT_SELECT_DATA;
	// Memory Allocation for select table will be handled in setupLftTableSelectSdr

	for (i=0; i<= switchp->nodeInfo.NumPorts; i++)
		StlAddPortToPortMask(portMask, i);

	if (fineGrained) {
		// Setting the value for the Oport Select Control
		// This is derived by the following formula
		// (hftControl.OportSelectMask.s.RC << 21) | (hftControl.OportSelectMask.s.VLLevel << 18) | (hftControl.OportSelectMask.s.AtTarget << 12)
		// With these default values, the result will be 0x83f000 which is default value
		hftControlData->Hft.Control->OportSelectMask.AsReg32 = 0;
		hftControlData->Hft.Control->OportSelectMask.s.RC = 0x4;
		hftControlData->Hft.Control->OportSelectMask.s.VLLevel = 0; 
		hftControlData->Hft.Control->OportSelectMask.s.AtTarget = 0x3f;
	
		hftControlData->Hft.Control->HashID = switchp->swIdx;

		// URTTypes and LutflagPktdropEn are all 0
		// If this changes in the future, it will need to be set
		
		// Setting HMASK and HSHIFT CSRs
		// We are limiting each node to 1 row, so no use for hash/rand bits for table select
		// Oport select will have 1-8 ports per node. 0x3F was found to be optimal for oport select, no need to shift.
		hftTableControl.OportSelect.HashRand.Mask = 0x3F;
		hftTableControl.TableSelect.HashRand.Mask = 0;
		hftTableControl.OportSelectAdaptive.HashRand.Mask = 0x3F;
		hftTableControl.TableSelectAdaptive.HashRand.Mask = 0;

		hftTableControl.OportSelect.HashRand.Shift = 0;
		hftTableControl.TableSelect.HashRand.Shift = 0;
		hftTableControl.OportSelectAdaptive.HashRand.Shift = 0;
		hftTableControl.TableSelectAdaptive.HashRand.Shift = 0;

		// FW will ignore the FDBEntrySize when writing LFTs and use a mod of 7
		// This is equivalent to FDB_ENTRY_8 which says that all oports in the row
		// should be considered valid.
		hftTableControl.FDBEntrySize = FDB_ENTRY_8;

		hftTableControl.TableSelect.DSelect1.Mask = 0x1fff;
		hftTableControl.TableSelect.DSelect1.Shift = 0x3;
		// 0x7 is the standard mask if only 1 of the 8 oports in the row is for the 
		// LID used. In FGAR/SDR mode, we want to make more available if we can. To
		// do this, we use the sdc value to determine exactly which bits we need
		// from the LID to get to the start of our oport group, then let the
		// hash/rand determine the remaining bits.
		hftTableControl.OportSelect.DSelect1.Mask = 0x7 ^ ((1 << topop->sdc)-1);
		hftTableControl.AtTargetMask = 0xe000;
		hftTableControl.TableSelectAdaptive = hftTableControl.TableSelect;
		hftTableControl.OportSelectAdaptive = hftTableControl.OportSelect;
		hftTableControl.FDBTop = 0x3ff; // 0x3ff is the default for LFT
		
	} else {
		// if fine grained is not possible, use typical LFT values for respective fields
		// Main differences are that we do not check the RC for adaptive routing, do not 
		// set adaptive selects, and do not make use of hash to allow SDR.
		hftControlData->Hft.Control->OportSelectMask.AsReg32 = 0;
		hftControlData->Hft.Control->OportSelectMask.s.AtTarget = 0x3f;

		hftTableControl.FDBEntrySize = FDB_ENTRY_8;
		hftTableControl.AtTargetMask = 0xe000;
		hftTableControl.TableSelect.DSelect1.Mask = 0x1fff;
		hftTableControl.TableSelect.DSelect1.Shift = 0x3;
		hftTableControl.OportSelect.DSelect1.Mask = 0x7;
		hftTableControl.FDBTop = 0x3ff; // 0x3ff is the default for LFT
	}

	if (sm_config.sm_debug_hft)
		IB_LOG_INFINI_INFO_FMT(__func__,"OportSelectMask 0x%x", hftControlData->Hft.Control->OportSelectMask.AsReg32);

	hftControlData->Hft.Control->SelectTop = setupLftTableSelectSdr(&hftSelectData->Hft.Select, fineGrained);
	if (!hftControlData->Hft.Control->SelectTop) {
		status = VSTATUS_BAD;
		goto fail;
	}

	VerifyTableSelects(switchp, &hftControlData->Hft.Control->OportSelectMask, hftSelectData->Hft.Select, hftControlData->Hft.Control->SelectTop + 1);

	SMP_ADDR_SET_DR(&addr, switchp->path);
	for (i = 0; i < switchp->switchInfo.HierarchicalRouteTableCap; i++) {
		// At Target Compare is the same in fine grained and non-fine grained
		hftTableControl.AtTargetCompare = i<<13;
		status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_DATA), (void *)&hftTableControlData);
		if (status != VSTATUS_OK) {
			IB_LOG_ERROR_FMT(__func__, "Failed to allocate memory for HFT Table Control "
				"table on switch %s, node guid " FMT_U64 ", with rc 0x%.8X",
				sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID, status);
			goto fail;
		}
		memset(hftTableControlData, 0, sizeof(STL_HFT_DATA));
		status = vs_pool_alloc(&sm_pool, sizeof(STL_HFT_TBL_CONTROL), &hftTableControlData->Hft.HftPtr);
		if (status != VSTATUS_OK) {
			IB_LOG_ERROR_FMT(__func__, "Failed to allocate memory for HFT Table Control "
				"table on switch %s, node guid " FMT_U64 ", with rc 0x%.8X",
				sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID, status);
			goto fail;
		}
		memset(hftTableControlData->Hft.HftPtr, 0, sizeof(STL_HFT_TBL_CONTROL));
		status = SM_Set_HFT_TableControl_Dispatch(fd_topology, i << 20,  &addr,
							&hftTableControl, portMask, portMask, sm_config.mkey, switchp, &sm_asyncDispatch);
		if (status != VSTATUS_OK) {
			IB_LOG_ERROR_FMT(__func__, "Failed to setup Linear FGAR Table Control"
				" on switch %s, node guid " FMT_U64 ", with rc 0x%.8X",
				sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID, status);
			goto fail;
		}
		hftTableControlData->TableType = STL_HFT_TABLE_CONTROL_DATA;
		hftTableControlData->TableNum = i;
		memcpy(hftTableControlData->Hft.TableControl, &hftTableControl, sizeof(STL_HFT_TBL_CONTROL));
		memcpy(hftTableControlData->Ports, portMask, STL_PORT_SELECTMASK_SIZE);
		hftTableControlData->next = switchp->hft[STL_HFT_TABLE_CONTROL_DATA];
		switchp->hft[STL_HFT_TABLE_CONTROL_DATA] = hftTableControlData;
		hftTableControlData = NULL;
	}

	status = SM_Set_HFT_Control_Dispatch(fd_topology, 0, &addr,
						hftControlData->Hft.Control, sm_config.mkey, switchp, &sm_asyncDispatch);
	if (status != VSTATUS_OK) {
		IB_LOG_ERROR_FMT(__func__, "Failed to setup Linear FGAR Control"
			" on switch %s, node guid " FMT_U64 ", with rc 0x%.8X",
			sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID, status);
		goto fail;
	}
	memcpy(hftControlData->Ports, portMask, STL_PORT_SELECTMASK_SIZE);
	hftControlData->next = switchp->hft[STL_HFT_CONTROL_DATA];
	switchp->hft[STL_HFT_CONTROL_DATA] = hftControlData;
	int selectCount = hftControlData->Hft.Control->SelectTop + 1;
	hftControlData = NULL;

	status = SM_Set_HFT_TableSelect_Dispatch(fd_topology, selectCount << 24, &addr,
						hftSelectData->Hft.Select, sm_config.mkey, switchp, &sm_asyncDispatch);
	if (status != VSTATUS_OK) {
		IB_LOG_ERROR_FMT(__func__, "Failed to setup Linear FGAR Table Select "
			" on switch %s, node guid " FMT_U64 ", with rc 0x%.8X",
			sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID, status);
		goto fail;
	}
	hftSelectData->TableSize = selectCount;
	memcpy(hftSelectData->Ports, portMask, STL_PORT_SELECTMASK_SIZE);
	hftSelectData->next = switchp->hft[STL_HFT_SELECT_DATA];
	switchp->hft[STL_HFT_SELECT_DATA] = hftSelectData;
	hftSelectData = NULL;

	return status;

fail:
	// hftp was never allocated memory here, so no need to free it
	if (hftControlData) {
		if (hftControlData->Hft.HftPtr)
			vs_pool_free(&sm_pool, hftControlData->Hft.HftPtr);
		vs_pool_free(&sm_pool, hftControlData);
	}
	if (hftSelectData) {
		if (hftSelectData->Hft.HftPtr)
			vs_pool_free(&sm_pool, hftSelectData->Hft.HftPtr);
		vs_pool_free(&sm_pool, hftSelectData);
	}
	if (hftTableControlData) {
		if (hftTableControlData->Hft.HftPtr)
			vs_pool_free(&sm_pool, hftTableControlData->Hft.HftPtr);
		vs_pool_free(&sm_pool, hftTableControlData);
	}
	return status;
}


static int
modify_send_lft_sdr_fgar(Topology_t * topop, Node_t * switchp, PORT* lft, int lidStart, int lidEnd)
{
	STL_LID lid;
	int modified = 0;

	if (!sm_IsLftFgarEnable(switchp))
		return 0;

	for (lid = lidStart; lid <= lidEnd; lid++) {
		// For LFT SDR FGAR, we never use the XBit, and it
		// should be masked off, but we should make sure it
		// isn't turned on for invalid routes.
		if (lft[lid-lidStart] == 0xff) {
			// Clear XBit on "no route" entry.
			lft[lid-lidStart] ^= 0x80;
		}
		modified = 1;
	}
	return modified;
}

Status_t
sm_write_full_lfts_by_block_sdr_fgar(Topology_t * topop, SwitchList_t * swlist, int rebalance)
{
	Status_t status = VSTATUS_OK;
	SwitchList_t *sw;
	Node_t *switchp;
	Port_t *swportp;
	int block;
	int sent_lft_sets = 0;
	uint16_t numBlocks = 1;
	uint32_t amod;
	size_t sizeLft;
	PORT* lftBlocks = NULL;
	SmpAddr_t addr;

	// LFTs are already calculated
	// Write the LFT blocks for this switch list

	sizeLft = sizeof(PORT) * sm_config.lft_multi_block * MAX_LFT_ELEMENTS_BLOCK;
	if (vs_pool_alloc(&sm_pool, sizeLft, (void**)&lftBlocks) != VSTATUS_OK) {
		IB_LOG_ERROR_FMT(__func__, "Failed to setup Linear Forwarding FGAR");
		return VSTATUS_BAD;
	}

	for (block = 0; block <= (topop->maxLid / MAX_LFT_ELEMENTS_BLOCK);
		 block += sm_config.lft_multi_block) {
		// IB_LOG_INFINI_INFO_FMT(__func__, "block %d topop->maxLid %d",
		// block, topop->maxLid);

		for_switch_list_switches(swlist, sw) {
			switchp = sw->switchp;
			// If this is an old switch, and we don't need a rebalance, skip it.
			if (bitset_test(&old_switchesInUse, switchp->swIdx) &&
				!sm_config.force_rebalance && !rebalance)
				continue;
			swportp = sm_get_port(switchp, 0);
			if (!sm_valid_port(swportp)) {
				IB_LOG_WARN_FMT(__func__,
								"Failed to get Port 0 of Switch " FMT_U64,
								switchp->nodeInfo.NodeGUID);
				status = VSTATUS_BAD;
				goto clearDispatch;
			}
			if (sm_config.sm_debug_routing) 
				IB_LOG_INFINI_INFO_FMT(__func__,
					"setting block %d for switch %s", block, sm_nodeDescString(switchp));

			numBlocks =
				(block + sm_config.lft_multi_block - 1 <=
				 (topop->maxLid /
				  MAX_LFT_ELEMENTS_BLOCK)) ? sm_config.lft_multi_block : (topop->maxLid /
																		  MAX_LFT_ELEMENTS_BLOCK)
				- block + 1;

			memcpy((void *)lftBlocks, (void *)&switchp->lft[block * MAX_LFT_ELEMENTS_BLOCK],
					numBlocks * MAX_LFT_ELEMENTS_BLOCK * sizeof(PORT));
			if (sm_IsLftFgarEnable(switchp) &&
				modify_send_lft_sdr_fgar(topop, switchp, lftBlocks,
					block * MAX_LFT_ELEMENTS_BLOCK, (block + numBlocks) * MAX_LFT_ELEMENTS_BLOCK)) {
				if (sm_config.sm_debug_routing)
					IB_LOG_INFINI_INFO_FMT(__func__,
						"modified block %d for switch %s", block, sm_nodeDescString(switchp));

			}

			amod = (numBlocks << 24) | block;
			smp_addr_set_stl_lr(topop, sm_lid, swportp->portData->lid, swportp, &addr);

			status = SM_Set_LFT_Dispatch(fd_topology, amod, &addr,
										(STL_LINEAR_FORWARDING_TABLE *) lftBlocks,
										numBlocks, sm_config.mkey, switchp, &sm_asyncDispatch);
			sent_lft_sets = 1;
			if (status != VSTATUS_OK) {
				IB_LOG_ERROR_FMT(__func__,
								 "Failed to setup Linear Forwarding Table "
								 "for blocks [%d %d] on switch %s, node guid " FMT_U64 ", "
								 "index %d, with rc 0x%.8X", block, block + numBlocks - 1,
								 sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID,
								 switchp->index, status);
				goto clearDispatch;
			}
		}
	}

	for_switch_list_switches(swlist, sw) {
		// Not writing a separate FGAR table at this point, this will only be needed for LFT Mode 3
		// Make sure we only try to write hierarchical attributes to switches that can support them
		if (!(sw->switchp->switchInfo.RoutingMode.Supported & STL_ROUTE_HIERARCHICAL)) continue;
		status = sm_write_lft_sdr_fgar_control(topop, sw->switchp);
		if (status != VSTATUS_OK) {
			IB_LOG_ERROR_FMT(__func__, "Failed to setup Linear Forwarding FGAR on switch %s" FMT_U64,
							sm_nodeDescString(sw->switchp), sw->switchp->nodeInfo.NodeGUID);
		}
	}

clearDispatch:
	vs_pool_free(&sm_pool, lftBlocks);

	if (!sent_lft_sets)
		return status;

	if (status != VSTATUS_OK) {
		sm_dispatch_clear(&sm_asyncDispatch);
	} else {
		status = sm_dispatch_wait(&sm_asyncDispatch);
		if (status != VSTATUS_OK) {
			sm_dispatch_clear(&sm_asyncDispatch);
			IB_LOG_INFINI_INFORC
				("sm_setup_full_lft_blocks: failed to service the dispatch queue for full LFT programming rc:",
				 status);
		}
	}

	return status;
}

Status_t
sm_setup_lft_sdr_fgar_lft_block(Topology_t * topop, Node_t * switchp, STL_LID lid_entry, SmpAddr_t * addr){
	Status_t status;
	uint16_t numBlocks = 1;
	int block;
	STL_LID start_lid;
	uint32_t amod;
	/* program the full LFT but write only the LFT blocks that correspond to the LID entry */

	/* program the LFT block that contains the LID entry */
	block = lid_entry >> 6;
	start_lid = lid_entry & ~0x3f;

	status = sm_write_lft_sdr_fgar_control(topop, switchp);
	if (status != VSTATUS_OK) {
		IB_LOG_ERROR_FMT(__func__, "Failed to setup SDR FGAR control for switch %s, node guid "
						 FMT_U64 ", index %d, with rc 0x%.8X",
						 sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID,
						 switchp->index, status);
		return status;
	}

	amod = (numBlocks << 24) | block;
	if (sm_IsLftFgarEnable(switchp) &&
		modify_send_lft_sdr_fgar(topop, switchp, switchp->lft,
			start_lid, (block + numBlocks) * MAX_LFT_ELEMENTS_BLOCK)) {
		if (sm_config.sm_debug_routing)
			IB_LOG_INFINI_INFO_FMT(__func__,
				"modified block %d for switch %s", block, sm_nodeDescString(switchp));

	}
	status = SM_Set_LFT(fd_topology, amod, addr,
		(STL_LINEAR_FORWARDING_TABLE *) & switchp->lft[start_lid], sm_config.mkey);

	if (status != VSTATUS_OK) {
		IB_LOG_ERROR_FMT(__func__, "Failed to setup Linear Forwarding Table "
						 "for LIDs 0x%.8X through 0x%.8X on switch %s, node guid " FMT_U64 ", "
						 "index %d, with rc 0x%.8X",
						 start_lid, start_lid+64, sm_nodeDescString(switchp),
						 switchp->nodeInfo.NodeGUID, switchp->index, status);
		return status;
	}

	return status;
}

Status_t
sm_send_lft_sdr_fgar(Topology_t * topop, Node_t * cnp)
{
	uint16_t currentSet;
	STL_LID  currentLid;
	uint16_t numBlocks = 1;
	Status_t status = VSTATUS_OK;
	Port_t *swportp;
	PORT*	lft=cnp->lft;
	PORT*	newlft = NULL;
	uint32_t amod;
	SmpAddr_t addr;
	const uint16_t lids_per_mad = sm_config.lft_multi_block * MAX_LFT_ELEMENTS_BLOCK;

	swportp = sm_get_port(cnp, 0);
	if (!sm_valid_port(swportp)) {
		IB_LOG_WARN_FMT(__func__, "Failed to get Port 0 of Switch " FMT_U64,
						cnp->nodeInfo.NodeGUID);
		return VSTATUS_BAD;
	}


	// TBD, if alloc fails, will 0xff be interpreted as override entry.  Revisit.
	// If alloc fails in LFT SDR FGAR, and we have 0xFF left, it should be ok as we
	// do not use the XBit unlike the original LFT FGAR implementation.
	size_t sizeLft = sizeof(PORT) * ROUNDUP(cnp->switchInfo.LinearFDBTop+1, MAX_LFT_ELEMENTS_BLOCK);
	if (vs_pool_alloc(&sm_pool, sizeLft, (void**)&newlft) == VSTATUS_OK) {
		memcpy((void *)newlft, (void *)cnp->lft, sizeLft);
		modify_send_lft_sdr_fgar(topop, cnp, newlft, 0, topop->maxLid);
		lft = newlft;
	}

	for (currentSet = 0, currentLid = 0; currentLid <= topop->maxLid;
		 currentSet += sm_config.lft_multi_block, currentLid += lids_per_mad) {
		numBlocks =
			(currentLid + lids_per_mad <=
			 topop->maxLid) ? sm_config.lft_multi_block : sm_config.lft_multi_block -
			(lids_per_mad - (topop->maxLid - currentLid + 1)) / MAX_LFT_ELEMENTS_BLOCK;

		amod = (numBlocks << 24) | currentSet;

		smp_addr_set_stl_lr(topop, sm_lid, swportp->portData->lid, swportp, &addr);

		status = SM_Set_LFT_Dispatch(fd_topology, amod, &addr,
									(STL_LINEAR_FORWARDING_TABLE *) &lft[currentLid], numBlocks, sm_config.mkey, cnp,
									&sm_asyncDispatch);

		if (status != VSTATUS_OK) {
			IB_LOG_ERROR_FMT(__func__, "Failed to setup Linear Forwarding "
							 "Table for LIDs 0x%.8X through 0x%.8X on switch %s, node guid "
							 FMT_U64 ", index %d, with rc 0x%.8X",
							 currentLid, currentLid + numBlocks * MAX_LFT_ELEMENTS_BLOCK - 1,
							 sm_nodeDescString(cnp), cnp->nodeInfo.NodeGUID, cnp->index,
							 status);
			break;
		}
	}

	vs_pool_free(&sm_pool, newlft);

	return (status);
}


#define STL_CORE_GRP_CORE_SW_BLK_START_OFFSET	64
#define STL_CORE_GRP_CORE_SW_BLK_END_OFFSET		127
#define STL_CORE_GRP_AGG_SW_BLK_START_OFFSET	1
#define STL_CORE_GRP_AGG_SW_BLK_END_OFFSET		63

#define STL_EDGE_GRP_AGG_SW_BLK_START_OFFSET	64
#define STL_EDGE_GRP_AGG_SW_BLK_END_OFFSET		127
#define STL_EDGE_GRP_EDGE_SW_BLK_START_OFFSET	1
#define STL_EDGE_GRP_EDGE_SW_BLK_END_OFFSET		63

static void dump_all_nodes_hlids(Topology_t * topop, char *topoName);
static void validate_all_nodes_hlids(Topology_t * topop, char *topoName);


static _inline const char *
dump_group_type_text(FattreeGroupType_t groupType)
{
	if (groupType == GROUP_TYPE_EDGE)
		return "Edge";
	else if (groupType == GROUP_TYPE_CORE)
		return "Core";
	else
		return "Unknown";
}

static  __inline__ FattreeGroupNode_t *
get_group_list_entry(Topology_t *topop, int classIndex, int groupIndex, int head)
{
	return ((head) ? topop->group_head[classIndex][groupIndex] : topop->group_tail[classIndex][groupIndex]);
}

static void
dump_switches_groups(Topology_t * topop, char *topoName)
{
	int groupIndex, classIndex;
	FattreeGroupNode_t *ftGrpSwp;
	FattreeGroupMapData_t *groupMap;

	IB_LOG_INFINI_INFO_FMT(__func__, " ");
	IB_LOG_INFINI_INFO_FMT(__func__, " ");
	IB_LOG_INFINI_INFO_FMT(__func__, "Discover Switches(%s Topology): Cores %d, Aggregates %d, Edges %d",
		topoName, topop->hlidInfo.coreSwitches, topop->hlidInfo.aggSwitches, topop->hlidInfo.edgeSwitches);

	// Process all Group Classes
	for (classIndex = FT_MAX_GROUP_CLASS - 1; classIndex >= 0; classIndex--) {
		// Process all Groups in the Group Classes
		for (groupIndex=0; groupIndex < FT_MAX_GROUP; groupIndex++) {
			// Process all switches in the Group
			if (get_group_list_entry(topop, classIndex, groupIndex, 1) != NULL) {
				FattreeGroupNode_t *groupPrvSwp = NULL;

				ftGrpSwp = get_group_list_entry(topop, classIndex, groupIndex, 0);
				groupMap = &topop->hlidInfo.groupMap[classIndex][groupIndex];

				IB_LOG_INFINI_INFO_FMT(__func__, " ");
				IB_LOG_INFINI_INFO_FMT(__func__, "Dump Group {Class %d Idx %d} Total Switches %d {cores %d, aggs %d, edges %d}",
					classIndex, sm_get_hlid_group_index(groupIndex),
					groupMap->switchesInGroup, groupMap->coreSwitches, groupMap->aggSwitches, groupMap->edgeSwitches);

				for_all_group_switches(topop, ftGrpSwp, classIndex, groupIndex) {
					FattreeGroup_t *group;

					group = (ftGrpSwp->secondaryInUse) ? &ftGrpSwp->switchp->group.secondary : &ftGrpSwp->switchp->group.primary;

					IB_LOG_INFINI_INFO_FMT(__func__, "[%02d:%02d] %s {%s} Tier %d GroupClass %d, Group %d %s",
						ftGrpSwp->switchp->group.primary.swIndex, ftGrpSwp->switchp->group.secondary.swIndex,
						sm_nodeDescString(ftGrpSwp->switchp), StlChipPersonalityToText(ftGrpSwp->switchp->personality),
						ftGrpSwp->switchp->tier, group->classIndex, sm_get_hlid_group_index(group->index),
						(ftGrpSwp->secondaryInUse) ? "{Secondary}" : "");
				}
			}
		}
	}
}

static void
dump_switch_map_group(Topology_t *topop, cl_qmap_t *cl_map)
{
	FattreeGroup_t *group;
	FattreeGroupNode_t *ftGrpSwp;
	cl_map_item_t *cl_map_item;

	for (cl_map_item = cl_qmap_head(cl_map); cl_map_item != cl_qmap_end(cl_map);
		cl_map_item = cl_qmap_next(cl_map_item)) {
		ftGrpSwp = (FattreeGroupNode_t *) cl_qmap_obj((const cl_map_obj_t * const) cl_map_item);

		group = (ftGrpSwp->secondaryInUse) ? &ftGrpSwp->switchp->group.secondary : &ftGrpSwp->switchp->group.primary;

		IB_LOG_INFINI_INFO_FMT(__func__, "[%02d:%02d] %s {%s} Tier %d GroupClass %d, Group %d %s",
			ftGrpSwp->switchp->group.primary.swIndex, ftGrpSwp->switchp->group.secondary.swIndex,
			sm_nodeDescString(ftGrpSwp->switchp), StlChipPersonalityToText(ftGrpSwp->switchp->personality),
			ftGrpSwp->switchp->tier, group->classIndex, sm_get_hlid_group_index(group->index),
			(ftGrpSwp->secondaryInUse) ? "{Secondary}" : "");
	}
}

static void
dump_switch_maps_groups(Topology_t *topop, char *topoName)
{
	int groupIndex, classIndex;
	FattreeGroupNode_t *ftGrpSwp;
	FattreeGroupMapData_t *groupMap;
	char groupTypeStr[10];

	IB_LOG_INFINI_INFO_FMT(__func__, " ");
	IB_LOG_INFINI_INFO_FMT(__func__, " ");
	IB_LOG_INFINI_INFO_FMT(__func__, "Discover Group Switch Maps(%s Topology)", topoName);

	// Process all Group Classes
	for (classIndex = FT_MAX_GROUP_CLASS - 1; classIndex >= 0; classIndex--) {
		// Process all Groups in the Group Classes
		for (groupIndex=0; groupIndex < FT_MAX_GROUP; groupIndex++) {
			// Process all switch maps of the Group
			ftGrpSwp = get_group_list_entry(topop, classIndex, groupIndex, 0);
			if (ftGrpSwp != NULL) {
				groupMap = &topop->hlidInfo.groupMap[classIndex][groupIndex];
				strcpy(groupTypeStr, dump_group_type_text(groupMap->groupType));

				IB_LOG_INFINI_INFO_FMT(__func__, "Dump %s Group {Class %d Idx %d} Switch Maps",
					groupTypeStr, classIndex, sm_get_hlid_group_index(groupIndex));

				// Process Group Core switch map
				IB_LOG_INFINI_INFO_FMT(__func__, "Core Switch Map - Core Switches %d",
					groupMap->coreSwitches);
				(void)dump_switch_map_group(topop, groupMap->coreSwitchMap);
				IB_LOG_INFINI_INFO_FMT(__func__, "");

				// Process Group Aggregate switch map
				IB_LOG_INFINI_INFO_FMT(__func__, "Aggregate Switch Map - Agg Switches %d",
					groupMap->aggSwitches);
				(void)dump_switch_map_group(topop, groupMap->aggSwitchMap);
				IB_LOG_INFINI_INFO_FMT(__func__, "");

				// Process Group Edge switch map
				IB_LOG_INFINI_INFO_FMT(__func__, "Edge Switch Map - Edge Switches %d",
					groupMap->edgeSwitches);
				(void)dump_switch_map_group(topop, groupMap->edgeSwitchMap);
				IB_LOG_INFINI_INFO_FMT(__func__, "=================== Dump of Map Completed ===================");
				IB_LOG_INFINI_INFO_FMT(__func__, "");
			}
		}
	}
}

static int
get_group_num_switches(Topology_t *topop, int classIndex, int groupIndex, STL_CHIP_PERSONALITIES cp)
{
	FattreeGroupMapData_t *groupMap;

	if (get_group_list_entry(topop, classIndex, groupIndex, 1) == NULL)
		return 0;

	groupMap = &topop->hlidInfo.groupMap[classIndex][groupIndex];

	switch(cp) {
	case CP_TIER_TREE_CORE_SWITCH:
		return groupMap->coreSwitches;
		break;
	case CP_TIER_TREE_AGG_SWITCH:
		return groupMap->aggSwitches;
		break;
	case CP_TIER_TREE_EDGE_SWITCH:
		return groupMap->edgeSwitches;
		break;
	default:
		return groupMap->switchesInGroup;
		break;
	}
}

void
check_group_hft_guid_switch_map(Node_t *switchp, int *classIndex, int *groupIndex,
	FattreeGroup_t *group, int primary, cl_map_item_t *cl_map_item)
{
	if (cl_map_item) {
		FattreeGuidMapNode_t *ftGuidMapSwp =
			(FattreeGuidMapNode_t *) cl_qmap_obj((const cl_map_obj_t * const) cl_map_item);
		FattreeGroup_t *grp = (primary) ? &ftGuidMapSwp->primary : &ftGuidMapSwp->secondary;
	
		if (group) {
			if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_LOW)
				IB_LOG_INFINI_INFO_FMT(__func__,
					"Checking %s switch index %d NodeGUID "FMT_U64".",
					sm_nodeDescString(switchp), grp->swIndex, switchp->nodeInfo.NodeGUID);

			if (group->swIndex != grp->swIndex) {
				IB_LOG_WARN_FMT(__func__,
					"Discovery route change detected, updating switch index from %d to %d for switch %s.",
					 group->swIndex, grp->swIndex, sm_nodeDescString(switchp));
				group->swIndex = grp->swIndex;
			}
		} else if (classIndex && groupIndex) {
			if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_LOW)
				IB_LOG_INFINI_INFO_FMT(__func__,
					"Checking %s class index %d group index %d NodeGUID "FMT_U64".",
					sm_nodeDescString(switchp), ftGuidMapSwp->group.classIndex, ftGuidMapSwp->group.index,
					switchp->nodeInfo.NodeGUID);

			if (*classIndex != grp->classIndex) {
				IB_LOG_WARN_FMT(__func__,
					"Discovery route change detected, updating class index from %d to %d for switch %s.",
					 *classIndex, grp->classIndex, sm_nodeDescString(switchp));
				*classIndex = grp->classIndex;
			}

			if (*groupIndex != grp->index) {
				IB_LOG_WARN_FMT(__func__,
					"Discovery route change detected, updating group index from %d to %d for switch %s.",
					 *groupIndex, grp->index, sm_nodeDescString(switchp));
				*groupIndex = grp->index;
			}
		} else {
			if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_LOW)
				IB_LOG_INFINI_INFO_FMT(__func__,
					"Checking %s switch personality %d (%s) tier %d NodeGUID "FMT_U64".",
					sm_nodeDescString(switchp), switchp->personality, StlChipPersonalityToText(switchp->personality),
					switchp->tier, switchp->nodeInfo.NodeGUID);

			if (switchp->personality != ftGuidMapSwp->personality) {
				IB_LOG_WARN_FMT(__func__,
					"Discovery route change detected, updating switch personality from %s to %s for switch %s.",
					 StlChipPersonalityToText(switchp->personality), StlChipPersonalityToText(ftGuidMapSwp->personality),
					 sm_nodeDescString(switchp));
				switchp->personality = ftGuidMapSwp->personality;
			}
			if (switchp->tier != ftGuidMapSwp->tier) {
				IB_LOG_WARN_FMT(__func__,
					"Discovery route change detected, updating switch tier from %d to %d for switch %s.",
					 switchp->tier, ftGuidMapSwp->tier,
					 sm_nodeDescString(switchp));
				switchp->tier = ftGuidMapSwp->tier;
			}
		}
	}
}

static Status_t
add_hft_guid_switch_map(FattreeGroupNode_t *ftGrpSwp)
{
	FattreeGroup_t *group;
	FattreeGuidMapNode_t *swp;

	group = (ftGrpSwp->secondaryInUse) ? &ftGrpSwp->switchp->group.secondary : &ftGrpSwp->switchp->group.primary;

	// Allocate memory for Group node list entry
	if (vs_pool_alloc(&sm_pool, sizeof(FattreeGuidMapNode_t), (void *)&swp)) {
		IB_LOG_WARN_FMT(__func__, "No memory to add switch %s to HFT GUID switch map.",
			sm_nodeDescString(ftGrpSwp->switchp));
		return VSTATUS_NOMEM;
	} else {
		swp->tier = ftGrpSwp->switchp->tier;
		swp->personality = ftGrpSwp->switchp->personality;
		memcpy(&swp->group, group, sizeof(FattreeGroup_t));
		memcpy(&swp->primary, &ftGrpSwp->switchp->group.primary, sizeof(FattreeGroup_t));
		memcpy(&swp->secondary, &ftGrpSwp->switchp->group.secondary, sizeof(FattreeGroup_t));

		if (cl_qmap_insert(sm_HftGuidSwitchMap,
			ftGrpSwp->switchp->nodeInfo.NodeGUID, &swp->mapObj.item) != &swp->mapObj.item) {
			IB_LOG_WARN_FMT(__func__, "Existing entry: NodeGUID "FMT_U64" [%02d:%02d] %s {%s} Tier %d Class %d, Group %d %s",
				ftGrpSwp->switchp->nodeInfo.NodeGUID,
				ftGrpSwp->switchp->group.primary.swIndex, ftGrpSwp->switchp->group.secondary.swIndex,
				sm_nodeDescString(ftGrpSwp->switchp), StlChipPersonalityToText(ftGrpSwp->switchp->personality),
				ftGrpSwp->switchp->tier, group->classIndex, sm_get_hlid_group_index(group->index),
				(ftGrpSwp->secondaryInUse) ? "{Secondary}" : "");

			// Deallocate memory for Group node list entry
			(void)vs_pool_free(&sm_pool, (void *)swp);
		} else {
			cl_qmap_set_obj(&swp->mapObj, swp);

			if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_LOW)
				IB_LOG_INFINI_INFO_FMT(__func__, "Added NodeGUID "FMT_U64" [%02d:%02d] %s {%s} Tier %d Class %d, Group %d %s",
					ftGrpSwp->switchp->nodeInfo.NodeGUID,
					ftGrpSwp->switchp->group.primary.swIndex, ftGrpSwp->switchp->group.secondary.swIndex,
					sm_nodeDescString(ftGrpSwp->switchp), StlChipPersonalityToText(ftGrpSwp->switchp->personality),
					ftGrpSwp->switchp->tier, group->classIndex, sm_get_hlid_group_index(group->index),
					(ftGrpSwp->secondaryInUse) ? "{Secondary}" : "");
		}
	}

	return VSTATUS_OK;
}

static Status_t
add_group_switch(Topology_t *topop, Node_t *switchp,
	int classIndex, int groupIndex,
	uint8_t SwBlockStartIndex, uint8_t SwBlockEndIndex,
	int primary, FattreeGroupType_t groupType, Node_t *neighborSwitchp, Node_t *expectedSwitchp)
{
	FattreeGroup_t *group, *expectedGroup = NULL;
	FattreeGroupNode_t *ftGrpSwp;
	FattreeGroupMapData_t *groupMap;
	cl_map_item_t *cl_map_item;

	if (groupIndex < 0 || groupIndex >= FT_MAX_GROUP) {
		IB_LOG_WARN_FMT(__func__, "Unable to add switch %s to Group: Invalid Group %d",
			sm_nodeDescString(switchp), groupIndex);
		return VSTATUS_BAD;
	}
	if (classIndex < 0 || classIndex >= FT_MAX_GROUP_CLASS) {
		IB_LOG_WARN_FMT(__func__, "Unable to add switch %s to Group: Invalid Group Class %d",
			sm_nodeDescString(switchp), classIndex);
		return VSTATUS_BAD;
	}
	if (groupType != GROUP_TYPE_EDGE && groupType != GROUP_TYPE_CORE) {
		IB_LOG_WARN_FMT(__func__, "Unable to add switch %s to Group: Invalid Group Type %d",
			sm_nodeDescString(switchp), groupType);
		return VSTATUS_BAD;
	}

	// Allocate memory for Group node list entry
	if (vs_pool_alloc(&sm_pool, sizeof(FattreeGroupNode_t), (void *)&ftGrpSwp)) {
		IB_LOG_WARN_FMT(__func__, "No memory to add switch %s to Group",
			sm_nodeDescString(switchp));
		return VSTATUS_NOMEM;
	}

	/*
	 * Access the HFT GUID Switch Map to verify Group data of the switch.
	 */
	if (sm_HftGuidSwitchMap != NULL) {
		cl_map_item = cl_qmap_get(sm_HftGuidSwitchMap, switchp->nodeInfo.NodeGUID);

		if (cl_map_item != cl_qmap_end(sm_HftGuidSwitchMap)) {
			// If a fault occurred, then the previous routes used to initially discovery
			// the switch might have been impacted; thereby, changing the discovery sequence
			// of when the SM discovers the switch.
			//
			// Check the HFT GUID Switch Map, as the last sanity check of the class and group
			// indices.
			(void)check_group_hft_guid_switch_map(switchp, &classIndex, &groupIndex, NULL, primary, cl_map_item);
		}
	}

	groupMap = &topop->hlidInfo.groupMap[classIndex][groupIndex];
	memset(ftGrpSwp, 0, sizeof(FattreeGroupNode_t));
	ftGrpSwp->groupType = groupType;
	if (primary) {
		group = &switchp->group.primary;
		if (expectedSwitchp)
			expectedGroup = &expectedSwitchp->group.primary;
	} else {
		ftGrpSwp->secondaryInUse = 1;
		group = &switchp->group.secondary;
		if (expectedSwitchp)
			expectedGroup = &expectedSwitchp->group.secondary;
	}

	// Set Group related fields
	group->type = groupType;
	group->index = groupIndex;
	group->classIndex = classIndex;
	group->swType = sm_get_hlid_switch_type(topop, switchp);
	group->neighborSwitchp = neighborSwitchp;	// Used for handling aggregate and edge switches

	/*
	 * Add switch to the list of switches in the Group.
	 */
	if (get_group_list_entry(topop, classIndex, groupIndex, 1) == NULL) {
		// Set index of the switch within the Group. Head of Group list.
		group->swIndex = SwBlockStartIndex;

		// Add switch to Group list
		ftGrpSwp->sw_next = NULL;
		ftGrpSwp->sw_prev = NULL;
		
		groupMap->switchesInGroup = 1;
		ftGrpSwp->switchp = switchp;

		topop->group_head[classIndex][groupIndex] = ftGrpSwp;
		topop->group_tail[classIndex][groupIndex] = ftGrpSwp;
	} else {
		FattreeGroupNode_t *groupLastSwp;
		uint8_t numSws = get_group_num_switches(topop, classIndex, groupIndex, switchp->personality);

		if (SwBlockStartIndex + numSws > SwBlockEndIndex) {
			IB_LOG_WARN_FMT(__func__, "Unable to add switch %s to Group: switch block offset %d limit exceeded.",
				sm_nodeDescString(switchp), SwBlockEndIndex);
			(void)vs_pool_free(&sm_pool, (void *)ftGrpSwp);
			return VSTATUS_BAD;
		}

		groupLastSwp = get_group_list_entry(topop, classIndex, groupIndex, 0);

		// Set index of the switch within the Group.  Tail of Group list
		group->swIndex = SwBlockStartIndex + numSws;

		// Add switch to Group list
		ftGrpSwp->sw_next = NULL;
		ftGrpSwp->sw_prev = groupLastSwp;

		groupMap->switchesInGroup++;
		ftGrpSwp->switchp = switchp;

		topop->group_tail[classIndex][groupIndex]->sw_next = ftGrpSwp;
		topop->group_tail[classIndex][groupIndex] = ftGrpSwp;
	}

	/*
	 * If fault has occurred, then override field settings with field values from
	 * the expected switch.
	 */
	if (expectedGroup) {
		group->swIndex = expectedGroup->swIndex;
		// Check whether a new neighbor was assigned due to some type of fault.
		if (group->neighborSwitchp) {
			if ((!expectedGroup->neighborSwitchp) ||
				group->neighborSwitchp->nodeInfo.NodeGUID != expectedGroup->neighborSwitchp->nodeInfo.NodeGUID) {
				group->expectedNeighborSwFault = 1;
				IB_LOG_INFINI_INFO_FMT( __func__,
					"Neighbor fault detected, switch %s NodeGUID "FMT_U64", assigned new neighbor.",
					sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID);
			}
		}
	}

	/*
	 * Access the HFT GUID Switch Map to verify Group data of the switch.
	 */
	if (sm_HftGuidSwitchMap != NULL) {
		cl_map_item = cl_qmap_get(sm_HftGuidSwitchMap, switchp->nodeInfo.NodeGUID);

		if (cl_map_item != cl_qmap_end(sm_HftGuidSwitchMap)) {
			// If a fault occurred, then the previous routes used to initially discovery
			// the switch might have been impacted; thereby, changing the discovery sequence
			// of when the SM discovers the switch.
			//
			// Check the HFT GUID Switch Map, as the last sanity check of the group data.
			(void)check_group_hft_guid_switch_map(switchp, NULL, NULL, group, primary, cl_map_item);
		} else {
			// New switch recently added to the fabric.  Add it to the HFT GUID Switch Map.
			(void)add_hft_guid_switch_map(ftGrpSwp);
		}
	}

	/*
	 * Update additional Group switch specific data.
	 */
	groupMap->groupType = groupType;

	switch(switchp->personality) {
	case CP_TIER_TREE_CORE_SWITCH:
		groupMap->coreSwitches++;

		// Add switch to the Group map 
		if (cl_qmap_insert(groupMap->coreSwitchMap,
			group->swIndex, &ftGrpSwp->mapObj.item) != &ftGrpSwp->mapObj.item) {
			IB_LOG_WARN_FMT(__func__,
				"Error, failed to add switch %s index %d to Group core switch map. Already in map!",
				sm_nodeDescString(switchp), group->swIndex);

			cl_map_item_t *cl_map_item = cl_qmap_get(groupMap->coreSwitchMap, group->swIndex);
			if (cl_map_item) {
				FattreeGroupNode_t *ftGrpSwp = (FattreeGroupNode_t *) cl_qmap_obj((const cl_map_obj_t * const) cl_map_item);
				IB_LOG_WARN_FMT(__func__,
					"Error, switch %s already using index %d in Group core switch map!",
					sm_nodeDescString(ftGrpSwp->switchp), group->swIndex);
			}
		} else {
			cl_qmap_set_obj(&ftGrpSwp->mapObj, ftGrpSwp);
		}
		break;
	case CP_TIER_TREE_AGG_SWITCH:
		groupMap->aggSwitches++;

		// Add switch to the Group map 
		if (cl_qmap_insert(groupMap->aggSwitchMap,
			group->swIndex, &ftGrpSwp->mapObj.item) != &ftGrpSwp->mapObj.item) {
			IB_LOG_WARN_FMT(__func__,
				"Error, failed to add switch %s index %d to Group aggregate switch map. Already in map!",
				sm_nodeDescString(switchp), group->swIndex);

			cl_map_item_t *cl_map_item = cl_qmap_get(groupMap->aggSwitchMap, group->swIndex);
			if (cl_map_item) {
				FattreeGroupNode_t *ftGrpSwp = (FattreeGroupNode_t *) cl_qmap_obj((const cl_map_obj_t * const) cl_map_item);
				IB_LOG_WARN_FMT(__func__,
					"Error, switch %s already using index %d in Group aggregate switch map!",
					sm_nodeDescString(ftGrpSwp->switchp), group->swIndex);
			}
		} else {
			cl_qmap_set_obj(&ftGrpSwp->mapObj, ftGrpSwp);
		}
		break;
	case CP_TIER_TREE_EDGE_SWITCH:
		groupMap->edgeSwitches++;

		// Add switch to the Group map 
		if (cl_qmap_insert(groupMap->edgeSwitchMap,
			group->swIndex, &ftGrpSwp->mapObj.item) != &ftGrpSwp->mapObj.item) {
			IB_LOG_WARN_FMT(__func__,
				"Error, failed to add switch %s index %d to Group edge switch map. Already in map!",
				sm_nodeDescString(switchp), group->swIndex);

			cl_map_item_t *cl_map_item = cl_qmap_get(groupMap->edgeSwitchMap, group->swIndex);
			if (cl_map_item) {
				FattreeGroupNode_t *ftGrpSwp = (FattreeGroupNode_t *) cl_qmap_obj((const cl_map_obj_t * const) cl_map_item);
				IB_LOG_WARN_FMT(__func__,
					"Error, switch %s already using index %d in Group edge switch map!",
					sm_nodeDescString(ftGrpSwp->switchp), group->swIndex);
			}
		} else {
			cl_qmap_set_obj(&ftGrpSwp->mapObj, ftGrpSwp);
		}
		break;
	default:
		break;
	}

	return VSTATUS_OK;
}

static Node_t *
get_group_expected_switch_neighbor(Topology_t *topop, Node_t *expectedSwitchp, Port_t **expectedNeighborPortp)
{
	Node_t *expectedNeighborSwitchp = NULL;

	if (expectedSwitchp && expectedNeighborPortp) {
		uint64_t expectedGuid = expectedSwitchp->nodeInfo.NodeGUID;
		
		*expectedNeighborPortp = NULL;
		expectedNeighborSwitchp = sm_find_guid(topop, expectedGuid);
		if (!expectedNeighborSwitchp) {
			IB_LOG_WARN_FMT( __func__,
				"the Failed to find expected neighbor to switch %s {%s} NodeGUID "FMT_U64" in current topology.",
				sm_nodeDescString(expectedSwitchp),
				StlChipPersonalityToText(expectedSwitchp->personality), expectedGuid);
		} else {
			Port_t *neighborPortp = sm_get_port(expectedNeighborSwitchp, 0);

			if (!sm_valid_port(neighborPortp) || neighborPortp->state <= IB_PORT_DOWN) {
				IB_LOG_WARN_FMT( __func__,
					"Failed to get expected neighbor switch %s {%s} NodeGUID "FMT_U64" port 0 in current topology.",
					sm_nodeDescString(expectedNeighborSwitchp),
					StlChipPersonalityToText(expectedNeighborSwitchp->personality), expectedGuid);
				return NULL;
			} else {
				*expectedNeighborPortp = neighborPortp;
				if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_LOW)
					IB_LOG_INFINI_INFO_FMT(__func__,
						"Using switch expected neighbor Tier %d SW %s {%s} group index %d port state %s",
						expectedNeighborSwitchp->tier, sm_nodeDescString(expectedNeighborSwitchp),
						StlChipPersonalityToText(expectedNeighborSwitchp->personality),
						expectedNeighborSwitchp->group.primary.index, StlPortStateToText(neighborPortp->state));
			}
		}
	}

	return expectedNeighborSwitchp;
}

static Status_t
add_group_switch_neighbor(Topology_t *topop, Node_t *switchp, Node_t *expectedSwitchp)
{
	Status_t status;
	Node_t *neighborSwitchp, *expectedNeighborSwitchp;
	Port_t *swportp, *nextPortp, *neighborPortp;
	int foundGroup = -1, useExpectedNeighbor = 1;


	for_all_physical_ports(switchp, swportp) {
		neighborPortp = NULL;
		if (!sm_valid_port(swportp) || swportp->state <= IB_PORT_DOWN)
			continue;

		/*
		 * Find Group assigned to a neighbor Core or Aggregate switch.
		 */
		neighborSwitchp = sm_find_node(topop, swportp->nodeno);
		if (!neighborSwitchp) continue;

		nextPortp = sm_get_port(neighborSwitchp, swportp->portno);
		if (!sm_valid_port(nextPortp) || nextPortp->state <= IB_PORT_DOWN)
			continue;

		switch (switchp->personality) {
		case CP_TIER_TREE_AGG_SWITCH:
			//
			// Try the expected neighbor switch to the Core switch. 
			if (useExpectedNeighbor) {
				useExpectedNeighbor = 0;

				if (expectedSwitchp) {
					if (!expectedSwitchp->group.secondary.neighborSwitchp) {
						IB_LOG_INFINI_INFO_FMT( __func__,
							"Expected Aggregate switch %s NodeGUID "FMT_U64", neighbor switch unavailable",
							sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID);
					} else {
						expectedNeighborSwitchp =
							get_group_expected_switch_neighbor(topop, expectedSwitchp->group.secondary.neighborSwitchp, &neighborPortp);

						if (!expectedNeighborSwitchp) {
							IB_LOG_WARN_FMT( __func__,
								"Failed to find expected Aggregate switch's neighbor switch %s {%s} NodeGUID "FMT_U64" in current topology.",
								sm_nodeDescString(expectedSwitchp->group.secondary.neighborSwitchp),
								StlChipPersonalityToText(expectedSwitchp->group.secondary.neighborSwitchp->personality),
								expectedSwitchp->group.secondary.neighborSwitchp->nodeInfo.NodeGUID);
						} else {
							if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_LOW)
								IB_LOG_INFINI_INFO_FMT(__func__,
									"Using Aggregate switch expected neighbor Tier %d SW %s {%s} group index %d port state %s",
									expectedNeighborSwitchp->tier, sm_nodeDescString(expectedNeighborSwitchp),
									StlChipPersonalityToText(expectedNeighborSwitchp->personality),
									expectedNeighborSwitchp->group.primary.index, StlPortStateToText(neighborPortp->state));

							if (expectedNeighborSwitchp->personality == CP_TIER_TREE_CORE_SWITCH) {
								if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_LOW)
									IB_LOG_INFINI_INFO_FMT(__func__,
										"Found expected neighbor Core Tier %d SW %s {%s} "FMT_STL_PORT" to Agg Tier %d SW %s {%s} "FMT_STL_PORT,
										expectedNeighborSwitchp->tier, sm_nodeDescString(expectedNeighborSwitchp),
										StlChipPersonalityToText(expectedNeighborSwitchp->personality), STL_PORT_PRINTARGS(nextPortp),
										switchp->tier, sm_nodeDescString(switchp), StlChipPersonalityToText(switchp->personality),
										STL_PORT_PRINTARGS(neighborPortp));

								// Add Aggregate switch to the Core Group (Secondary Group).
								status = add_group_switch(topop, switchp,
									expectedNeighborSwitchp->group.primary.classIndex, expectedNeighborSwitchp->group.primary.index,
									STL_CORE_GRP_AGG_SW_BLK_START_OFFSET, STL_CORE_GRP_AGG_SW_BLK_END_OFFSET, 0, GROUP_TYPE_CORE,
									expectedNeighborSwitchp, expectedSwitchp);

								if (status == VSTATUS_OK) {
									if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_LOW)
										IB_LOG_INFINI_INFO_FMT(__func__, "Added Tier %d SW %s {%s} to Core Group {C:%d,G:%d,S:%d}",
											switchp->tier, sm_nodeDescString(switchp), StlChipPersonalityToText(switchp->personality),
											switchp->group.secondary.classIndex, switchp->group.secondary.index, switchp->group.secondary.swIndex);

									return status;
								} else {
									IB_LOG_INFINI_INFO_FMT(__func__, "Agg switch expected neighbor failed, use neighbor Tier %d SW %s {%s} "FMT_STL_PORT,
										neighborSwitchp->tier, sm_nodeDescString(neighborSwitchp),
										StlChipPersonalityToText(neighborSwitchp->personality), STL_PORT_PRINTARGS(swportp));
								}
							}
						}
					}
				}
			}

			//
			// Try the current neighbor node to the Core switch. 
			if (neighborSwitchp->personality == CP_TIER_TREE_CORE_SWITCH) {
				if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_LOW)
					IB_LOG_INFINI_INFO_FMT(__func__, "Found neighbor Tier %d SW %s {%s} "FMT_STL_PORT" to Tier %d SW %s {%s} "FMT_STL_PORT,
						neighborSwitchp->tier, sm_nodeDescString(neighborSwitchp),
						StlChipPersonalityToText(neighborSwitchp->personality), STL_PORT_PRINTARGS(nextPortp),
						switchp->tier, sm_nodeDescString(switchp), StlChipPersonalityToText(switchp->personality), STL_PORT_PRINTARGS(swportp));

				if (foundGroup == -1) {
					foundGroup = neighborSwitchp->group.primary.index;

					// Add Aggregate switch to the Core Group (Secondary Group).
					status = add_group_switch(topop, switchp, neighborSwitchp->group.primary.classIndex, neighborSwitchp->group.primary.index,
						STL_CORE_GRP_AGG_SW_BLK_START_OFFSET, STL_CORE_GRP_AGG_SW_BLK_END_OFFSET, 0, GROUP_TYPE_CORE,
						neighborSwitchp, expectedSwitchp);

					if (status == VSTATUS_OK) {
						if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_LOW)
							IB_LOG_INFINI_INFO_FMT(__func__, "Added Tier %d SW %s {%s} to Core Group {C:%d,G:%d,S:%d}",
								switchp->tier, sm_nodeDescString(switchp), StlChipPersonalityToText(switchp->personality),
								switchp->group.secondary.classIndex, switchp->group.secondary.index, switchp->group.secondary.swIndex);
					}
					continue;
				}

				if (foundGroup == neighborSwitchp->group.primary.index)
					continue;

				if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_HIGH)
					IB_LOG_WARN_FMT(__func__, "Tier %d SW %s {%s} already in Core Group {C:%d,G:%d,S:%d}: Ignore adding to %s {%s} Group {C:%d,G:%d}",
						switchp->tier, sm_nodeDescString(switchp), StlChipPersonalityToText(switchp->personality),
						switchp->group.secondary.classIndex, switchp->group.secondary.index, switchp->group.secondary.swIndex,
						sm_nodeDescString(neighborSwitchp), StlChipPersonalityToText(neighborSwitchp->personality),
						neighborSwitchp->group.primary.classIndex, neighborSwitchp->group.primary.index);
			}
			break;

		case CP_TIER_TREE_EDGE_SWITCH:
			//
			// Try the expected neighbor switch to the Edge switch. 
			if (useExpectedNeighbor) {
				useExpectedNeighbor = 0;

				if (expectedSwitchp) {
					if (!expectedSwitchp->group.primary.neighborSwitchp) {
						IB_LOG_INFINI_INFO_FMT( __func__,
							"Expected Edge switch %s NodeGUID "FMT_U64", neighbor switch unavailable",
							sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID);
					} else {
						expectedNeighborSwitchp =
							get_group_expected_switch_neighbor(topop, expectedSwitchp->group.primary.neighborSwitchp, &neighborPortp);

						if (!expectedNeighborSwitchp) {
							IB_LOG_WARN_FMT( __func__,
								"Failed to find expected Edge switch's neighbor switch %s {%s} NodeGUID "FMT_U64" in current topology.",
								sm_nodeDescString(expectedSwitchp->group.primary.neighborSwitchp),
								StlChipPersonalityToText(expectedSwitchp->group.primary.neighborSwitchp->personality),
								expectedSwitchp->group.primary.neighborSwitchp->nodeInfo.NodeGUID);
						} else {
							if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_LOW)
								IB_LOG_INFINI_INFO_FMT(__func__,
									"Using Edge switch expected neighbor Tier %d SW %s {%s} group index %d port state %s",
									expectedNeighborSwitchp->tier, sm_nodeDescString(expectedNeighborSwitchp),
									StlChipPersonalityToText(expectedNeighborSwitchp->personality),
									expectedNeighborSwitchp->group.primary.index, StlPortStateToText(neighborPortp->state));

							switch (expectedNeighborSwitchp->personality) {
							case CP_TIER_TREE_AGG_SWITCH:	// In 3-tier fattree
							case CP_TIER_TREE_CORE_SWITCH:  // In 2-tier fattree
								if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_LOW)
									IB_LOG_INFINI_INFO_FMT(__func__,
										"Found expected neighbor Tier %d Group %d SW %s {%s} "FMT_STL_PORT" to Tier %d SW %s {%s} "FMT_STL_PORT,
										expectedNeighborSwitchp->tier, expectedNeighborSwitchp->group.primary.index,
										sm_nodeDescString(expectedNeighborSwitchp),
										StlChipPersonalityToText(expectedNeighborSwitchp->personality), STL_PORT_PRINTARGS(nextPortp),
										switchp->tier, sm_nodeDescString(switchp), StlChipPersonalityToText(switchp->personality), STL_PORT_PRINTARGS(swportp));

								// Add Edge switch to the Edge Group (Primary Group).
								status = add_group_switch(topop, switchp, expectedNeighborSwitchp->group.primary.classIndex,
									expectedNeighborSwitchp->group.primary.index,
									STL_EDGE_GRP_EDGE_SW_BLK_START_OFFSET, STL_EDGE_GRP_EDGE_SW_BLK_END_OFFSET, 1, GROUP_TYPE_EDGE,
									expectedNeighborSwitchp, expectedSwitchp);

								if (status == VSTATUS_OK) {
									if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_LOW)
										IB_LOG_INFINI_INFO_FMT(__func__, "Added Tier %d SW %s {%s} to Edge Group {C:%d,G:%d,S:%d}",
											switchp->tier, sm_nodeDescString(switchp), StlChipPersonalityToText(switchp->personality),
											switchp->group.primary.classIndex, switchp->group.primary.index, switchp->group.primary.swIndex);

									return status;
								} else {
									IB_LOG_INFINI_INFO_FMT(__func__, "Edge switch expected neighbor failed, use neighbor Tier %d SW %s {%s} "FMT_STL_PORT,
										neighborSwitchp->tier, sm_nodeDescString(neighborSwitchp),
										StlChipPersonalityToText(neighborSwitchp->personality), STL_PORT_PRINTARGS(swportp));
								}
								break;

							default:
								break;
							}
						}
					}
				}
			}

			//
			// Try the current neighbor node to the Edge switch.
			switch (neighborSwitchp->personality) {
			case CP_TIER_TREE_AGG_SWITCH:	// In 3-tier fattree
			case CP_TIER_TREE_CORE_SWITCH:  // In 2-tier fattree
				if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_LOW)
					IB_LOG_INFINI_INFO_FMT(__func__, "Found neighbor Agg Tier %d Group %d SW %s {%s} "FMT_STL_PORT" to Edge Tier %d SW %s {%s} "FMT_STL_PORT,
						neighborSwitchp->tier, neighborSwitchp->group.primary.index,
						sm_nodeDescString(neighborSwitchp), StlChipPersonalityToText(neighborSwitchp->personality), STL_PORT_PRINTARGS(nextPortp),
						switchp->tier, sm_nodeDescString(switchp), StlChipPersonalityToText(switchp->personality), STL_PORT_PRINTARGS(swportp));

				if (foundGroup == -1) {
					foundGroup = neighborSwitchp->group.primary.index;

					// Add Edge switch to the Edge Group (Primary Group).
					status = add_group_switch(topop, switchp, neighborSwitchp->group.primary.classIndex, neighborSwitchp->group.primary.index,
						STL_EDGE_GRP_EDGE_SW_BLK_START_OFFSET, STL_EDGE_GRP_EDGE_SW_BLK_END_OFFSET, 1, GROUP_TYPE_EDGE,
						neighborSwitchp, expectedSwitchp);

					if (status == VSTATUS_OK) {
						if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_LOW)
							IB_LOG_INFINI_INFO_FMT(__func__, "Added Tier %d SW %s {%s} to Edge Group {C:%d,G:%d,S:%d}",
								switchp->tier, sm_nodeDescString(switchp), StlChipPersonalityToText(switchp->personality),
								switchp->group.primary.classIndex, switchp->group.primary.index, switchp->group.primary.swIndex);
					}
					continue;
				}

				if (foundGroup == neighborSwitchp->group.primary.index)
					continue;

				if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_HIGH)
					IB_LOG_WARN_FMT(__func__, "Tier %d SW %s {%s} already in Edge Group {C:%d,G:%d,S:%d}: Ignore adding to %s {%s} Group {C:%d,G:%d}",
						switchp->tier, sm_nodeDescString(switchp), StlChipPersonalityToText(switchp->personality),
						switchp->group.secondary.classIndex, switchp->group.secondary.index, switchp->group.secondary.swIndex,
						sm_nodeDescString(neighborSwitchp), StlChipPersonalityToText(neighborSwitchp->personality),
						neighborSwitchp->group.primary.classIndex, neighborSwitchp->group.primary.index);
				break;
			default:
				break;
			}

		default:
			break;
		}
	}

	return ((foundGroup == -1) ? VSTATUS_NOT_FOUND : VSTATUS_OK);
}

static Status_t
fattree_hlid_discover(Topology_t * topop)
{
	Status_t status = VSTATUS_BAD;
	FattreeGroupNode_t *ftGrpSwp;
	FattreeGroupMapData_t *groupMap;
	Port_t* smaportp, *portp;
	STL_LID lid;
	int classIndex, groupIndex;


	if (topop->maxTier < 1 || topop->maxTier > 3)
		return VSTATUS_BAD;

	if (topop->hlidRouteMethod != HLID_ROUTE_BY_GROUP) 
		return VSTATUS_BAD;

	if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_MEDIUM) {
		IB_LOG_INFINI_INFO_FMT(__func__, "");
		IB_LOG_INFINI_INFO_FMT(__func__, "");
		IB_LOG_INFINI_INFO_FMT(__func__, "Discovery of HLIDs (%d-Tier Group HLID format) Total Nodes %d",
			topop->maxTier, topop->num_nodes);
		IB_LOG_INFINI_INFO_FMT(__func__, "Discovery of Switch HLIDs - Total Switches %d",
			topop->num_sws);
	}

	for (classIndex = FT_MAX_GROUP_CLASS - 1; classIndex >= 0; classIndex--) {
		// Process all Groups in the Group Classes
		for (groupIndex=0; groupIndex < FT_MAX_GROUP; groupIndex++) {
			// Process all switches in the Group
			if (get_group_list_entry(topop, classIndex, groupIndex, 1) != NULL) {
				ftGrpSwp = get_group_list_entry(topop, classIndex, groupIndex, 0);
				groupMap = &topop->hlidInfo.groupMap[classIndex][groupIndex];

				if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_MEDIUM) {
					IB_LOG_INFINI_INFO_FMT(__func__, "");
					IB_LOG_INFINI_INFO_FMT(__func__, "Discover Group {Class %d Idx %d} Total Switches %d {cores %d, aggs %d, edges %d}",
						classIndex, sm_get_hlid_group_index(groupIndex),
						groupMap->switchesInGroup, groupMap->coreSwitches, groupMap->aggSwitches, groupMap->edgeSwitches);
				}

				for_all_group_switches(topop, ftGrpSwp, classIndex, groupIndex) {
					FattreeGroup_t *group;

					group = (ftGrpSwp->secondaryInUse) ? &ftGrpSwp->switchp->group.secondary : &ftGrpSwp->switchp->group.primary;

					if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_MEDIUM) {
						IB_LOG_INFINI_INFO_FMT(__func__, "[%02d:%02d] %s {%s} Tier %d GroupType %d GroupClass %d, Group %d %s",
							ftGrpSwp->switchp->group.primary.swIndex, ftGrpSwp->switchp->group.secondary.swIndex,
							sm_nodeDescString(ftGrpSwp->switchp), StlChipPersonalityToText(ftGrpSwp->switchp->personality),
							ftGrpSwp->switchp->tier, group->type, group->classIndex, sm_get_hlid_group_index(group->index),
							(ftGrpSwp->secondaryInUse) ? "{Secondary}" : "");
					}

					smaportp = sm_get_port( ftGrpSwp->switchp, 0);
					if (!sm_valid_port(smaportp) || (smaportp->state <= IB_PORT_DOWN))
						continue;

					lid = sm_routing_func_fattree_get_hierarchical_lid(topop, ftGrpSwp->switchp, smaportp);
					if (lid == STL_LID_RESERVED) {
						// Mark the switch down for now.
						sm_mark_switch_down(topop, ftGrpSwp->switchp);
						IB_LOG_ERROR_FMT(__func__,
										"Failed to get HLID; Switch %s nodeGuid "
										FMT_U64 "; Setting Switch Down",
										sm_nodeDescString(ftGrpSwp->switchp), ftGrpSwp->switchp->nodeInfo.NodeGUID);
						continue;
					}

					status = topop->routingModule->funcs.discover_node(topop, ftGrpSwp->switchp, NULL);
				}
			}
		}
	}

	if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_MEDIUM) {
		IB_LOG_INFINI_INFO_FMT(__func__, "============= Discovery of Switch HLIDs Completed =============");
		IB_LOG_INFINI_INFO_FMT(__func__, "Discovery of all Switch Ports HLIDs");
	}

	for (classIndex = FT_MAX_GROUP_CLASS - 1; classIndex >= 0; classIndex--) {
		// Process all Groups in the Group Classes
		for (groupIndex=0; groupIndex < FT_MAX_GROUP; groupIndex++) {
			// Process all switches in the Group
			if (get_group_list_entry(topop, classIndex, groupIndex, 1) != NULL) {
				ftGrpSwp = get_group_list_entry(topop, classIndex, groupIndex, 0);
				groupMap = &topop->hlidInfo.groupMap[classIndex][groupIndex];

				if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_MEDIUM) {
					IB_LOG_INFINI_INFO_FMT(__func__, "");
					IB_LOG_INFINI_INFO_FMT(__func__, "Discover Group {Class %d Idx %d} Total Switches %d {cores %d, aggs %d, edges %d}",
						classIndex, sm_get_hlid_group_index(groupIndex),
						groupMap->switchesInGroup, groupMap->coreSwitches, groupMap->aggSwitches, groupMap->edgeSwitches);
				}

				for_all_group_switches(topop, ftGrpSwp, classIndex, groupIndex) {
					FattreeGroup_t *group;

					group = (ftGrpSwp->secondaryInUse) ? &ftGrpSwp->switchp->group.secondary : &ftGrpSwp->switchp->group.primary;

					if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_MEDIUM) {
						IB_LOG_INFINI_INFO_FMT(__func__, "[%02d:%02d] %s {%s} Tier %d GroupType %d GroupClass %d, Group %d %s",
							ftGrpSwp->switchp->group.primary.swIndex, ftGrpSwp->switchp->group.secondary.swIndex,
							sm_nodeDescString(ftGrpSwp->switchp), StlChipPersonalityToText(ftGrpSwp->switchp->personality),
							ftGrpSwp->switchp->tier, group->type, group->classIndex, sm_get_hlid_group_index(group->index),
							(ftGrpSwp->secondaryInUse) ? "{Secondary}" : "");
					}

					for_all_physical_ports(ftGrpSwp->switchp, portp) {
						if (!sm_valid_port(portp) || (portp->state <= IB_PORT_DOWN))
							continue;

						status = topop->routingModule->funcs.discover_node_port(topop, ftGrpSwp->switchp, portp, NULL);
					}
				}
			}
		}
	}
	if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_MEDIUM) {
		IB_LOG_INFINI_INFO_FMT(__func__, "============= Discovery of all Switch Ports HLIDs Completed =============");
	}

	return VSTATUS_OK;
}

Node_t *
get_group_expected_node(Node_t *nodep)
{
	Node_t *expectedNodep;
	uint64_t guid = nodep->nodeInfo.NodeGUID;


	expectedNodep = sm_find_guid(&old_topology, guid);
	if (!expectedNodep) {
		IB_LOG_WARN_FMT( __func__,
			"Failed to find expected node %s NodeGUID "FMT_U64" in previous topology",
			sm_nodeDescString(nodep), nodep->nodeInfo.NodeGUID);
	} else {
		if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_HIGH) {
			if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {
				IB_LOG_INFINI_INFO_FMT(__func__, "Found expected Tier %d SW %s {%s} Group {C:%d,G:%d,S:%d}",
					nodep->tier, sm_nodeDescString(nodep), StlChipPersonalityToText(nodep->personality),
					expectedNodep->group.primary.classIndex, sm_get_hlid_group_index(expectedNodep->group.primary.index),
					expectedNodep->group.primary.swIndex);
			} else {
				IB_LOG_INFINI_INFO_FMT(__func__, "Found expected Tier %d node %s {%s}",
					nodep->tier, sm_nodeDescString(nodep), StlChipPersonalityToText(nodep->personality));
			}
		}
	}

	return expectedNodep;
}

Status_t
validate_group_switch(Topology_t * topop, Node_t *switchp, Node_t *expectedSwitchp, char *swLabel)
{
	Status_t status = VSTATUS_OK;

	if (topology_passcount == 0 || !expectedSwitchp)
		return status;

	//
	// Validate Primary Group fields
	if (switchp->group.primary.classIndex != expectedSwitchp->group.primary.classIndex ||
		switchp->group.primary.index != expectedSwitchp->group.primary.index ||
		switchp->group.primary.swIndex != expectedSwitchp->group.primary.swIndex) {
			status = VSTATUS_MISMATCH;
			IB_LOG_WARN_FMT(__func__, "Mismatch Primary group Tier %d SW %s {%s} %s Group {C:%d,G:%d,S:%d}, expected {C:%d,G:%d,S:%d}",
				switchp->tier, sm_nodeDescString(switchp), StlChipPersonalityToText(switchp->personality), swLabel,
				switchp->group.primary.classIndex, sm_get_hlid_group_index(switchp->group.primary.index),
				switchp->group.primary.swIndex,
				expectedSwitchp->group.primary.classIndex, sm_get_hlid_group_index(expectedSwitchp->group.primary.index),
				expectedSwitchp->group.primary.swIndex);
	}

	if (!switchp->group.primary.expectedNeighborSwFault && switchp->group.primary.neighborSwitchp) {
		if (!expectedSwitchp->group.primary.neighborSwitchp) {
			status = VSTATUS_MISMATCH;
			IB_LOG_WARN_FMT( __func__,
				"Mismatch Primary group neighbor switch of %s switch %s NodeGUID "FMT_U64", expected neighbor switch unavailable",
				swLabel, sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID);
		} else {
			uint64_t guid = switchp->group.primary.neighborSwitchp->nodeInfo.NodeGUID;
			uint64_t expectedGuid = expectedSwitchp->group.primary.neighborSwitchp->nodeInfo.NodeGUID;

			if (switchp->group.primary.neighborSwitchp->nodeInfo.NodeGUID != expectedSwitchp->group.primary.neighborSwitchp->nodeInfo.NodeGUID) {
				status = VSTATUS_MISMATCH;
				IB_LOG_WARN_FMT( __func__,
					"Mismatch Primary group %s SW %s neighbor SW %s NodeGUID "FMT_U64", expected neighbor switch %s NodeGUID "FMT_U64,
					swLabel, sm_nodeDescString(switchp), sm_nodeDescString(switchp->group.primary.neighborSwitchp),
					switchp->group.primary.neighborSwitchp->nodeInfo.NodeGUID,
					sm_nodeDescString(expectedSwitchp->group.primary.neighborSwitchp),
					expectedSwitchp->group.primary.neighborSwitchp->nodeInfo.NodeGUID);

				Node_t *expectedNeighborSwitchp = sm_find_guid(topop, expectedGuid);

				if (!expectedNeighborSwitchp) {
					IB_LOG_WARN_FMT( __func__,
						"Failed to find expected neighbor switch %s NodeGUID "FMT_U64,
						sm_nodeDescString(expectedSwitchp->group.primary.neighborSwitchp), expectedGuid);
				} else {
					Port_t *swportp = sm_get_port(expectedNeighborSwitchp, 0);

					IB_LOG_INFINI_INFO_FMT(__func__, "Valid expected neighbor Tier %d SW %s {%s} group index %d port state %s",
						expectedNeighborSwitchp->tier, sm_nodeDescString(expectedNeighborSwitchp),
						StlChipPersonalityToText(expectedNeighborSwitchp->personality),
						expectedNeighborSwitchp->group.primary.index,
						((sm_valid_port(swportp)) ? StlPortStateToText(swportp->state) : "NA"));
				}
			}
		}
	}

	//
	// Validate Secondary Group fields
	if (!switchp->group.secondary.expectedNeighborSwFault) {
		if (switchp->group.secondary.classIndex != expectedSwitchp->group.secondary.classIndex ||
			switchp->group.secondary.index != expectedSwitchp->group.secondary.index ||
			switchp->group.secondary.swIndex != expectedSwitchp->group.secondary.swIndex) {
				status = VSTATUS_MISMATCH;
				IB_LOG_WARN_FMT(__func__, "Mismatch Secondary group Tier %d SW %s {%s} %s Group {C:%d,G:%d,S:%d}, expected {C:%d,G:%d,S:%d}",
					switchp->tier, sm_nodeDescString(switchp), StlChipPersonalityToText(switchp->personality), swLabel,
					switchp->group.secondary.classIndex, sm_get_hlid_group_index(switchp->group.secondary.index),
					switchp->group.secondary.swIndex,
					expectedSwitchp->group.secondary.classIndex, sm_get_hlid_group_index(expectedSwitchp->group.secondary.index),
					expectedSwitchp->group.secondary.swIndex);
		}

		if (switchp->group.secondary.neighborSwitchp) {
			if (!expectedSwitchp->group.secondary.neighborSwitchp) {
				status = VSTATUS_MISMATCH;
				IB_LOG_WARN_FMT( __func__,
					"Mismatch Secondary group neighbor switch of %s switch %s NodeGUID "FMT_U64", expected neighbor switch unavailable",
					swLabel, sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID);
			} else {
				uint64_t guid = switchp->group.secondary.neighborSwitchp->nodeInfo.NodeGUID;
				uint64_t expectedGuid = expectedSwitchp->group.secondary.neighborSwitchp->nodeInfo.NodeGUID;

				if (switchp->group.secondary.neighborSwitchp->nodeInfo.NodeGUID != expectedSwitchp->group.secondary.neighborSwitchp->nodeInfo.NodeGUID) {
					status = VSTATUS_MISMATCH;
					IB_LOG_WARN_FMT( __func__,
						"Mismatch Secondary group %s SW %s neighbor SW %s NodeGUID "FMT_U64", expected neighbor switch %s NodeGUID "FMT_U64,
						swLabel, sm_nodeDescString(switchp), sm_nodeDescString(switchp->group.secondary.neighborSwitchp),
						switchp->group.secondary.neighborSwitchp->nodeInfo.NodeGUID,
						sm_nodeDescString(expectedSwitchp->group.secondary.neighborSwitchp),
						expectedSwitchp->group.secondary.neighborSwitchp->nodeInfo.NodeGUID);

					Node_t *expectedNeighborSwitchp = sm_find_guid(topop, expectedGuid);

					if (!expectedNeighborSwitchp) {
						IB_LOG_WARN_FMT( __func__,
							"Failed to find expected neighbor switch %s NodeGUID "FMT_U64,
							sm_nodeDescString(expectedSwitchp->group.secondary.neighborSwitchp), expectedGuid);
					} else {
						Port_t *swportp = sm_get_port(expectedNeighborSwitchp, 0);

						IB_LOG_INFINI_INFO_FMT(__func__, "Valid expected neighbor Tier %d SW %s {%s} group index %d port state %s",
							expectedNeighborSwitchp->tier, sm_nodeDescString(expectedNeighborSwitchp),
							StlChipPersonalityToText(expectedNeighborSwitchp->personality),
							expectedNeighborSwitchp->group.secondary.index,
							((sm_valid_port(swportp)) ? StlPortStateToText(swportp->state) : "NA"));
					}
				}
			}
		}
	}

	return status;
}

Node_t *
get_expected_group(Node_t *switchp, Node_t *oldTopoSwitchp, int swsInGroup, int maxSws, int *tierGroups)
{
	Node_t * expectedSwitchp = NULL;

	switch (switchp->personality) {
	case CP_TIER_TREE_CORE_SWITCH:
	case CP_TIER_TREE_AGG_SWITCH:
		if (topology_passcount == 0) {
			if (swsInGroup >= maxSws) {
				(*tierGroups)++;
			}
		} else {
			if (!oldTopoSwitchp) {
				if (swsInGroup >= maxSws) {
					(*tierGroups)++;
				}
				IB_LOG_WARN_FMT( __func__,
					"Found %s switch %s NodeGUID "FMT_U64", expected switch unavailable",
					StlChipPersonalityToText(switchp->personality), sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID);
			} else if (switchp->nodeInfo.NodeGUID == oldTopoSwitchp->nodeInfo.NodeGUID) {
				*tierGroups = oldTopoSwitchp->group.primary.index;
				expectedSwitchp = oldTopoSwitchp;
				if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_HIGH)
					IB_LOG_INFINI_INFO_FMT(__func__, "Switch %s node GUIDs are the same %s - Set groups %d and return expected.",
						sm_nodeDescString(switchp), StlChipPersonalityToText(switchp->personality), *tierGroups);
			} else {
				IB_LOG_WARN_FMT( __func__,
					"Found %s %s NodeGUID "FMT_U64", expected %s %s NodeGUID "FMT_U64,
					StlChipPersonalityToText(switchp->personality), sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID,
					StlChipPersonalityToText(oldTopoSwitchp->personality), sm_nodeDescString(oldTopoSwitchp),
					oldTopoSwitchp->nodeInfo.NodeGUID);

				// Try to find the node in the old topology.
				expectedSwitchp = get_group_expected_node(switchp);
				if (expectedSwitchp) {
					*tierGroups = expectedSwitchp->group.primary.index;
					if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_HIGH)
						IB_LOG_INFINI_INFO_FMT(__func__, "Using expected Tier %d %s %s group index %d",
							switchp->tier, StlChipPersonalityToText(expectedSwitchp->personality), sm_nodeDescString(expectedSwitchp),
							expectedSwitchp->group.primary.index);
				} else {
					IB_LOG_WARN_FMT( __func__,
						"Failed to find expected %s switch %s NodeGUID "FMT_U64" in previous topology",
						StlChipPersonalityToText(switchp->personality), sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID);

					if (swsInGroup >= maxSws) {
						(*tierGroups)++;
					}
				}
			}
		}
		break;

	case CP_TIER_TREE_EDGE_SWITCH:
		if (topology_passcount) {
			if (!oldTopoSwitchp) {
				IB_LOG_WARN_FMT( __func__,
					"Found %s switch %s NodeGUID "FMT_U64", expected switch unavailable",
					StlChipPersonalityToText(switchp->personality), sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID);
			} else if (switchp->nodeInfo.NodeGUID != oldTopoSwitchp->nodeInfo.NodeGUID) {
				IB_LOG_WARN_FMT( __func__,
					"Found %s %s NodeGUID "FMT_U64", expected %s %s NodeGUID "FMT_U64,
					StlChipPersonalityToText(switchp->personality), sm_nodeDescString(switchp), switchp->nodeInfo.NodeGUID,
					StlChipPersonalityToText(oldTopoSwitchp->personality), sm_nodeDescString(oldTopoSwitchp),
					oldTopoSwitchp->nodeInfo.NodeGUID);

				// Try to find the node in the old topology.
				expectedSwitchp = get_group_expected_node(switchp);
				if (expectedSwitchp) {
					if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_HIGH)
						IB_LOG_INFINI_INFO_FMT(__func__, "Using expected Tier %d SW %s Edge group index %d",
							switchp->tier, sm_nodeDescString(switchp), expectedSwitchp->group.primary.index);
				}
			} else {
				expectedSwitchp = oldTopoSwitchp;
				if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_HIGH)
					IB_LOG_INFINI_INFO_FMT(__func__, "Edge SW %s node GUIDs are the same %s and return expected.",
						sm_nodeDescString(switchp), StlChipPersonalityToText(switchp->personality));
			}
		}
		break;

	default:
		break;
	}

	return expectedSwitchp;
}

static void
init_hft_guid_switch_map(Topology_t * topop)
{
	Status_t status;
	int groupIndex, classIndex;
	FattreeGroupNode_t *ftGrpSwp;

	if (sm_HftGuidSwitchMap != NULL)
		return;

	// Initialize the quick maps that store the sorted GUID switch list
	status = vs_pool_alloc(&sm_pool, sizeof(cl_qmap_t),
		(void *)&sm_HftGuidSwitchMap);
	if (status != VSTATUS_OK)
		IB_FATAL_ERROR_NODUMP("Failed to allocate GUID switch map");
	cl_qmap_init(sm_HftGuidSwitchMap, NULL);

	/*
	 * First successful SM sweep of the fabric, add all switches to the HFT GUID Switch Map.
	 */

	// Process all Group Classes
	for (classIndex = FT_MAX_GROUP_CLASS - 1; classIndex >= 0; classIndex--) {
		// Process all Groups in the Group Classes
		for (groupIndex=0; groupIndex < FT_MAX_GROUP; groupIndex++) {
			// Process all switches in the Group
			if (get_group_list_entry(topop, classIndex, groupIndex, 1) != NULL) {
				FattreeGroupNode_t *groupPrvSwp = NULL;

				ftGrpSwp = get_group_list_entry(topop, classIndex, groupIndex, 0);

				for_all_group_switches(topop, ftGrpSwp, classIndex, groupIndex) {
					FattreeGroup_t *group;
					cl_map_item_t *cl_map_item;

					group = (ftGrpSwp->secondaryInUse) ? &ftGrpSwp->switchp->group.secondary : &ftGrpSwp->switchp->group.primary;

					cl_map_item = cl_qmap_get(sm_HftGuidSwitchMap, ftGrpSwp->switchp->nodeInfo.NodeGUID);

					if (cl_map_item == cl_qmap_end(sm_HftGuidSwitchMap)) {
						(void)add_hft_guid_switch_map(ftGrpSwp);
					}
				}
			}
		}
	}
}

Status_t
sm_fattree_hlid_init_switches_groups(Topology_t * topop)
{
	Status_t status;
	int t;
	Node_t	*switchp, *oldTopoSwitchp;


	if (topology_passcount) {
		if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_HIGH) {
			(void)dump_switches_groups(&old_topology, "Old");
			if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_MEDIUM) {
				(void)dump_switch_maps_groups(&old_topology, "Old");
			}
			(void)dump_all_nodes_hlids(&old_topology, "Old");
		}

		if (sm_HftGuidSwitchMap == NULL)
			(void)init_hft_guid_switch_map(&old_topology);
	}

	for (t=sm_rt_dscvy_config.Fattree.tierCount-1; t>=0; t--) {
		int tierCoreGroups = 0, tierEdgeGroups = 0;

		// Get next switch in old topology
		oldTopoSwitchp = old_topology.tier_head[t];

		// Process fattree info of all tier switches
		for_all_tier_switches(topop, switchp, t) {
			int swsInGroup, maxSws = 1;
			Node_t *expectedSwitchp = NULL;

			switchp->group.primary.index = -1;

			/*
			 * Use the Core and Aggregate switches to determine the number of Groups
			 * in their respective t tier.
			 *
			 * Assign Core and Aggregate switches to a specific Group.  Group assignment
			 * for Edge switches will use the Group assigned to their partner Core/Aggregate
			 * switch.  The following configuration parameters are used to determine how to
			 * group the switches.
			 *
			 * 3-TIER:
			 * Core Switches:		AggSwitchPerCoreGroups
			 * Aggregate Switches:	AggSwitchPerEdgeGroups
			 * Edge Switches:		EdgeSwitchPerEdgeGroups
			 *
			 * 2-TIER:
			 * Core Switches:		AggSwitchPerEdgeGroups
			 * Edge Switches:		EdgeSwitchPerEdgeGroups
			 */
			switch (switchp->personality) {
			case CP_TIER_TREE_CORE_SWITCH:
				/*
				 * Add Core switch to the Core Group
				 */
				swsInGroup = get_group_num_switches(topop, switchp->group.primary.classIndex, tierCoreGroups, switchp->personality);
				if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_LOW)
					IB_LOG_INFINI_INFO_FMT(__func__, "Core switches in Group {C:%d,G:%d} is %d",
						switchp->group.primary.classIndex, sm_get_hlid_group_index(tierCoreGroups), swsInGroup);

				// Determine the maximum number of Core switches in the Core Group
				if (topop->maxTier == FT_2TIER_TREE)
					maxSws = sm_config.hierarchicalFTreeRouting.aggSwitchPerEdgeGroups;
				else if (topop->maxTier == FT_3TIER_TREE)
					maxSws = sm_config.hierarchicalFTreeRouting.aggSwitchPerCoreGroups;

				// Get the appropriate Core Group Core switch by referencing the old topology. 
				expectedSwitchp = get_expected_group(switchp, oldTopoSwitchp, swsInGroup, maxSws, &tierCoreGroups);

				// Add switch to the group
				status = add_group_switch(topop, switchp, switchp->group.primary.classIndex,
					tierCoreGroups, STL_CORE_GRP_CORE_SW_BLK_START_OFFSET, STL_CORE_GRP_CORE_SW_BLK_END_OFFSET,
					1, GROUP_TYPE_CORE, NULL, expectedSwitchp);

				if (status == VSTATUS_OK) {
					if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_LOW)
						IB_LOG_INFINI_INFO_FMT(__func__, "Added Tier %d SW %s {%s} to Core Group {C:%d,G:%d,S:%d}",
							switchp->tier, sm_nodeDescString(switchp), StlChipPersonalityToText(switchp->personality),
							switchp->group.primary.classIndex, sm_get_hlid_group_index(switchp->group.primary.index),
							switchp->group.primary.swIndex);
				}

				if (sm_rt_dscvy_config.debug)
					(void)validate_group_switch(topop, switchp, expectedSwitchp, "Core");
				break;

			case CP_TIER_TREE_AGG_SWITCH:
				/*
				 * Add Aggregate switch to the Edge Group (Primary Group)
				 */
				swsInGroup = get_group_num_switches(topop, switchp->group.primary.classIndex, tierEdgeGroups, switchp->personality);

				if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_LOW)
					IB_LOG_INFINI_INFO_FMT(__func__, "Aggregate switches in Edge Group {C:%d, G:%d} is %d",
						switchp->group.primary.classIndex, sm_get_hlid_group_index(tierEdgeGroups), swsInGroup);

				// Determine the maximum number of Aggregate switches in the Edge Group
				maxSws = sm_config.hierarchicalFTreeRouting.aggSwitchPerEdgeGroups;

				// Get the appropriate Edge Group Aggregate switch by referencing the old topology. 
				expectedSwitchp = get_expected_group(switchp, oldTopoSwitchp, swsInGroup, maxSws, &tierEdgeGroups);

				// Add switch to the group
				status = add_group_switch(topop, switchp, switchp->group.primary.classIndex,
					tierEdgeGroups, STL_EDGE_GRP_AGG_SW_BLK_START_OFFSET, STL_EDGE_GRP_AGG_SW_BLK_END_OFFSET,
					1, GROUP_TYPE_EDGE, NULL, expectedSwitchp);

				if (status == VSTATUS_OK) {
					if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_LOW)
						IB_LOG_INFINI_INFO_FMT(__func__, "Added Tier %d SW %s {%s} to Edge Group {C:%d,G:%d,S:%d}",
							switchp->tier, sm_nodeDescString(switchp), StlChipPersonalityToText(switchp->personality),
							switchp->group.primary.classIndex, sm_get_hlid_group_index(switchp->group.primary.index),
							switchp->group.primary.swIndex);

					// Aggregate switch was added to Edge Group.  Aggregate switch
					// also needs to be added to the appropriate Core Group.  Find
					// Group assigned to the neighbor Core or Aggregate switch.
					if (add_group_switch_neighbor(topop, switchp, expectedSwitchp) != VSTATUS_OK) {
						IB_LOG_WARN_FMT(__func__, "Failed to find neighbor switch Group for aggregate switch %s",
							sm_nodeDescString(switchp));
					}
				}

				if (sm_rt_dscvy_config.debug)
					(void)validate_group_switch(topop, switchp, expectedSwitchp, "Agg");
				break;

			case CP_TIER_TREE_EDGE_SWITCH:
				/*
				 * Add Edge switch to the Edge Group (Primary Group)
				 */
				// Get the appropriate Edge Group Edge switch by referencing the old topology. 
				expectedSwitchp = get_expected_group(switchp, oldTopoSwitchp, swsInGroup, maxSws, NULL);

				// Add Edge switch to the appropriate Edge Group.
				if (add_group_switch_neighbor(topop, switchp, expectedSwitchp) != VSTATUS_OK) {
					IB_LOG_WARN_FMT(__func__, "Failed to find neighbor switch Group for edge switch %s",
						sm_nodeDescString(switchp));
				}

				if (sm_rt_dscvy_config.debug)
					(void)validate_group_switch(topop, switchp, expectedSwitchp, "Edge");
				break;

			default:
				break;
			}

			// Get next switch in old topology
			if (oldTopoSwitchp)
				oldTopoSwitchp = oldTopoSwitchp->sw_next;
		}
	}

	if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_HIGH) {
		(void)dump_switches_groups(topop, "New");
		if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_MEDIUM) {
			(void)dump_switch_maps_groups(topop, "New");
		}
		(void)dump_all_nodes_hlids(topop, "New");
	}

	if (sm_rt_dscvy_config.debug)
		(void)validate_all_nodes_hlids(topop, "New");

	status = fattree_hlid_discover(topop);

	return VSTATUS_OK;
}

STL_LID
sm_routing_func_fattree_get_hierarchical_lid(Topology_t *topop, Node_t * nodep, const Port_t* portp)
{
	Node_t *switchp = NULL;
	Port_t *tportp = NULL;
	STL_HLID hlid;
	STL_LID lid = STL_LID_RESERVED;

	if (sm_config.lid_strategy != LID_STRATEGY_HIERARCHICAL)
		return lid;

	memset(&hlid, 0, sizeof(STL_HLID));

	// For CAs, need neighbor switch to construct HLID.
	if (nodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {
		switchp = nodep;
		tportp = (Port_t *)portp;
	} else {
		Node_t *nnodep = sm_find_node(topop, portp->nodeno);
		
		if (nnodep && nnodep->nodeInfo.NodeType == NI_TYPE_SWITCH) {
			Port_t* nportp = sm_get_port(nnodep, portp->portno);

			if (sm_valid_port(nportp) && nportp->state > IB_PORT_DOWN)
				switchp = nnodep;
				tportp = nportp;
		}
		
		if (!switchp) {
			// Neighbor not yet known.  If this is HSM, pick up the LID from config.
			if (nodep->index == 0 && portp->index == sm_config.port) {
				lid = (sm_config.lid != STL_LID_RESERVED) ? sm_config.lid : (1<<sm_config.lmc);

				if (sm_rt_dscvy_config.debug)
					IB_LOG_INFINI_INFO_FMT(__func__, "Using configured SM LID 0x%x used on "FMT_STL_PORT" node %s",
						lid, STL_PORT_PRINTARGS(portp), sm_nodeDescString(nodep));
			} else {
				IB_LOG_ERROR_FMT( __func__,
					"Failed to find neighbor node %d from NodeGUID "FMT_U64" Port %d"FMT_PN,
					portp->nodeno, nodep->nodeInfo.NodeGUID, portp->index, sm_GetLogPortName(portp));
			}
			return lid;
		}
	}

	//
	// Select the appropriate HLID format to use.
	switch (topop->maxTier) {
	case FT_2TIER_TREE:
		switch (topop->hlidRouteMethod) {
		case HLID_ROUTE_BY_GROUP:
			// Use Group Routing method.
			if (switchp->group.primary.swIndex == 0) {
				IB_LOG_ERROR_FMT( __func__,
					"Invalid Group switch index %d for switch %s",
					switchp->group.primary.swIndex, (char*)nodep->nodeDesc.NodeString);
			} else {
				hlid.Tree.TwoTier.GroupRoute.s.T = sm_get_hlid_terminal_id(topop, nodep, tportp);
				hlid.Tree.TwoTier.GroupRoute.s.Group =  sm_get_hlid_group_index(switchp->group.primary.index);
				hlid.Tree.TwoTier.GroupRoute.s.GroupClass = switchp->group.primary.classIndex;
				hlid.Tree.TwoTier.GroupRoute.s.SwitchInGroup = sm_get_hlid_switch_index(switchp->group.primary.swIndex);
				hlid.Tree.TwoTier.GroupRoute.s.SwitchType = sm_get_hlid_switch_type(topop, switchp);

				lid = hlid.Tree.TwoTier.GroupRoute.AsReg32;

				if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_LOW)
					IB_LOG_INFINI_INFO_FMT(__func__,"2-Tier HLID 0x%x {C:%d,G:%d,S:%d,T:%d} node %s",
						lid,
						hlid.Tree.TwoTier.GroupRoute.s.GroupClass,
						hlid.Tree.TwoTier.GroupRoute.s.Group,
						hlid.Tree.TwoTier.GroupRoute.s.SwitchInGroup,
						hlid.Tree.TwoTier.GroupRoute.s.T,
						(char*)nodep->nodeDesc.NodeString);
			}
			break;
		case HLID_ROUTE_BY_TIER:
			// Use Tier Routing method.
			hlid.Tree.TwoTier.TierRoute.s.T = sm_get_hlid_terminal_id(topop, nodep, tportp);
			// Internal tier switch index is zero relative.
			hlid.Tree.TwoTier.TierRoute.s.SwitchInTier = switchp->tierIndex + 1;
			hlid.Tree.TwoTier.TierRoute.s.Tier = switchp->tier;
			lid = hlid.Tree.TwoTier.TierRoute.AsReg32;
			if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_LOW)
				IB_LOG_INFINI_INFO_FMT(__func__,"2-Tier HLID 0x%x {nt:%s,no:%d,ix:%d}-{S:%d,Tier:%d}  node %s",
					lid,
					((nodep->nodeInfo.NodeType == NI_TYPE_CA) ? "CA" : "SW"), portp->portno, tportp->index,
					hlid.Tree.TwoTier.TierRoute.s.SwitchInTier, hlid.Tree.TwoTier.TierRoute.s.Tier,
					(char*)nodep->nodeDesc.NodeString);
			break;
		case HLID_ROUTE_BY_SWITCH:
			// Use Switch Routing method.
			hlid.Tree.TwoTier.SwitchRoute.s.T = sm_get_hlid_terminal_id(topop, nodep, tportp);
			// Internal switch index is zero relative.
			hlid.Tree.TwoTier.SwitchRoute.s.SwitchNumber = switchp->swIdx + 1;
			lid = hlid.Tree.TwoTier.SwitchRoute.AsReg32;

			if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_LOW)
				IB_LOG_INFINI_INFO_FMT(__func__,"2-Tier HLID 0x%x {nt:%s,no:%d,ix:%d}-{S:%d,T:%d} node %s",
					lid,
					((nodep->nodeInfo.NodeType == NI_TYPE_CA) ? "CA" : "SW"),
					portp->portno, tportp->index,
					hlid.Tree.TwoTier.SwitchRoute.s.SwitchNumber, hlid.Tree.TwoTier.SwitchRoute.s.T,
					(char*)nodep->nodeDesc.NodeString);
			break;
		default:
			if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_LOW)
				IB_LOG_ERROR_FMT( __func__,
					"2-Tier routing method %d not supported for node %s NodeGUID "FMT_U64" Port %d"FMT_PN,
					topop->maxTier, (char*)nodep->nodeDesc.NodeString, nodep->nodeInfo.NodeGUID, portp->index,
					sm_GetLogPortName(portp));
			break;
		}
		break;

	case FT_3TIER_TREE:
		switch (topop->hlidRouteMethod) {
		case HLID_ROUTE_BY_GROUP:
			// Use Group Routing method.
			hlid.Tree.ThreeTier.GroupRoute.s.T = sm_get_hlid_terminal_id(topop, nodep, tportp);
			hlid.Tree.ThreeTier.GroupRoute.s.SwitchType = sm_get_hlid_switch_type(topop, switchp);

			// Aggregate switches are in both Edge and Core Groups. The DLID address
			// of an Aggregate switch is its switch number in its Core Group combined
			// with its Core Group.
			if (switchp->personality == CP_TIER_TREE_AGG_SWITCH) {
				// Internal Group index is zero relative.
				hlid.Tree.ThreeTier.GroupRoute.s.Group =  sm_get_hlid_group_index(switchp->group.secondary.index);
				hlid.Tree.ThreeTier.GroupRoute.s.GroupClass = switchp->group.secondary.classIndex;
				hlid.Tree.ThreeTier.GroupRoute.s.SwitchInGroup = sm_get_hlid_switch_index(switchp->group.secondary.swIndex);
			} else {
				// Internal Group index is zero relative.
				hlid.Tree.ThreeTier.GroupRoute.s.Group =  sm_get_hlid_group_index(switchp->group.primary.index);
				hlid.Tree.ThreeTier.GroupRoute.s.GroupClass = switchp->group.primary.classIndex;
				hlid.Tree.ThreeTier.GroupRoute.s.SwitchInGroup = sm_get_hlid_switch_index(switchp->group.primary.swIndex);
			}

			if (hlid.Tree.ThreeTier.GroupRoute.s.SwitchInGroup == 0) {
				IB_LOG_ERROR_FMT( __func__,
					"Invalid Group switch index %d for switch %s",
					hlid.Tree.ThreeTier.GroupRoute.s.SwitchInGroup, (char*)nodep->nodeDesc.NodeString);
			} else {
				lid = hlid.Tree.ThreeTier.GroupRoute.AsReg32;
			}

			if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_LOW)
				IB_LOG_INFINI_INFO_FMT(__func__,"3-Tier HLID 0x%x {C:%d,G:%d,S:%d,T:%d} node %s",
					lid,
					hlid.Tree.ThreeTier.GroupRoute.s.GroupClass,
					hlid.Tree.ThreeTier.GroupRoute.s.Group,
					hlid.Tree.ThreeTier.GroupRoute.s.SwitchInGroup,
					hlid.Tree.ThreeTier.GroupRoute.s.T,
					(char*)nodep->nodeDesc.NodeString);
			break;
		case HLID_ROUTE_BY_SWITCH:
			// Use Switch Routing method.
			hlid.Tree.ThreeTier.SwitchRoute.s.T = sm_get_hlid_terminal_id(topop, nodep, tportp);
			// Internal switch index is zero relative.
			hlid.Tree.ThreeTier.SwitchRoute.s.SwitchNumber = switchp->swIdx + 1;
			lid = hlid.Tree.ThreeTier.SwitchRoute.AsReg32;
			if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_LOW)
				IB_LOG_INFINI_INFO_FMT(__func__,"3-Tier HLID 0x%x {nt:%d:%s,no:%d,ix:%d}-{S:%d,T:%d} node %s",
					lid,
					nodep->nodeInfo.NodeType, ((nodep->nodeInfo.NodeType == NI_TYPE_CA) ? "CA" : "SW"),
					portp->portno, tportp->index,
					hlid.Tree.ThreeTier.SwitchRoute.s.SwitchNumber, hlid.Tree.ThreeTier.SwitchRoute.s.T,
					(char*)nodep->nodeDesc.NodeString);
			break;
		default:
			if (sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_HIGH) {
				IB_LOG_ERROR_FMT( __func__,
					"Routing method %d for tier %d not supported for node %s NodeGUID "FMT_U64" Port %d"FMT_PN,
					topop->hlidRouteMethod, topop->maxTier, (char*)nodep->nodeDesc.NodeString,
					nodep->nodeInfo.NodeGUID, portp->index, sm_GetLogPortName(portp));
			}
			break;
		}
		break;

	default:
		if (topop->maxTier != 0 && sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_HIGH) {
			IB_LOG_ERROR_FMT( __func__,
				"HLID format for tier %d not supported for node %s NodeGUID "FMT_U64" Port %d"FMT_PN,
				topop->maxTier, (char*)nodep->nodeDesc.NodeString, nodep->nodeInfo.NodeGUID, portp->index,
				sm_GetLogPortName(portp));
		}
		break;
	}

	if (lid == STL_LID_RESERVED) {
		if (topop->maxTier != 0 && sm_rt_dscvy_config.debug > SM_ROUTE_DISCOVERY_DEBUG_LEVEL_HIGH) {
			IB_LOG_ERROR_FMT( __func__,
				"Failed to get HLID for tier %d node %s NodeGUID "FMT_U64" Port %d"FMT_PN,
				topop->maxTier, (char*)nodep->nodeDesc.NodeString, nodep->nodeInfo.NodeGUID, portp->index,
				sm_GetLogPortName(portp));
		}
	}

	return lid;
}

void
sm_dump_node_port_hlid(Topology_t * topop, Node_t *nodep, STL_LID lid)
{
	STL_HLID hlid;
	char cpstr[50];

	memset(&hlid, 0, sizeof(STL_HLID));

	sprintf(cpstr, "%s",
		(nodep->nodeInfo.NodeType == NI_TYPE_CA) ? "" : StlChipPersonalityToText(nodep->personality));

	switch (topop->hlidRouteMethod) {
	case HLID_ROUTE_BY_GROUP:
		switch (topop->maxTier) {
		case FT_2TIER_TREE:
			hlid.Tree.TwoTier.GroupRoute.AsReg32 = lid;
			IB_LOG_INFINI_INFO_FMT(__func__,"Tier %d Node %s %s HLID 0x%x {C:%d,G:%d,S:%d,T:%d}",
				nodep->tier,
				(char*)nodep->nodeDesc.NodeString, cpstr,
				hlid.Tree.TwoTier.GroupRoute.AsReg32,
				hlid.Tree.TwoTier.GroupRoute.s.GroupClass,
				hlid.Tree.TwoTier.GroupRoute.s.Group,
				hlid.Tree.TwoTier.GroupRoute.s.SwitchInGroup,
				hlid.Tree.TwoTier.GroupRoute.s.T);
			break;
		case FT_3TIER_TREE:
			hlid.Tree.ThreeTier.GroupRoute.AsReg32 = lid;
			IB_LOG_INFINI_INFO_FMT(__func__,"Tier %d Node %s %s HLID 0x%x {C:%d,G:%d,S:%d,T:%d}",
				nodep->tier,
				(char*)nodep->nodeDesc.NodeString, cpstr,
				hlid.Tree.ThreeTier.GroupRoute.AsReg32,
				hlid.Tree.ThreeTier.GroupRoute.s.GroupClass,
				hlid.Tree.ThreeTier.GroupRoute.s.Group,
				hlid.Tree.ThreeTier.GroupRoute.s.SwitchInGroup,
				hlid.Tree.ThreeTier.GroupRoute.s.T);
			break;
		default:
			break;
		}
		break;

	case HLID_ROUTE_BY_SWITCH:
		switch (topop->maxTier) {
		case FT_2TIER_TREE:
			hlid.Tree.TwoTier.SwitchRoute.AsReg32 = lid;
			IB_LOG_INFINI_INFO_FMT(__func__,"Tier %d Node %s %s HLID 0x%x [S:%d,T:%d]",
				nodep->tier,
				(char*)nodep->nodeDesc.NodeString, cpstr,
				hlid.Tree.TwoTier.SwitchRoute.AsReg32,
				hlid.Tree.TwoTier.SwitchRoute.s.SwitchNumber,
				hlid.Tree.TwoTier.SwitchRoute.s.T);
			break;
		case FT_3TIER_TREE:
			hlid.Tree.ThreeTier.SwitchRoute.AsReg32 = lid;
			IB_LOG_INFINI_INFO_FMT(__func__,"Tier %d Node %s %s HLID 0x%x [S:%d,T:%d]",
				nodep->tier,
				(char*)nodep->nodeDesc.NodeString, cpstr,
				hlid.Tree.ThreeTier.SwitchRoute.AsReg32,
				hlid.Tree.ThreeTier.SwitchRoute.s.SwitchNumber,
				hlid.Tree.ThreeTier.SwitchRoute.s.T);
			break;
		default:
			break;
		}
		break;

	case HLID_ROUTE_BY_TIER:
		if (topop->maxTier == FT_2TIER_TREE) {
			hlid.Tree.TwoTier.TierRoute.AsReg32 = lid;
			IB_LOG_INFINI_INFO_FMT(__func__,"Tier %d Node %s %s HLID 0x%x [S:%d,Tier:%d]",
				nodep->tier,
				(char*)nodep->nodeDesc.NodeString, cpstr,
				 hlid.Tree.TwoTier.TierRoute.AsReg32,
				hlid.Tree.TwoTier.TierRoute.s.SwitchInTier,
				hlid.Tree.TwoTier.TierRoute.s.Tier);
		}
		break;
	default:
		break;
	}
}

static void
dump_all_nodes_hlids(Topology_t * topop, char *topoName)
{
	Node_t *nodep;
	Port_t* smaportp;
	STL_LID lid;
	char bufstr[10];

	if (topop->maxTier < 1 || topop->maxTier > 3)
		return;

	switch (topop->hlidRouteMethod) {
	case HLID_ROUTE_BY_GROUP:
		strcpy(bufstr, "Group"); 
		break;
	case HLID_ROUTE_BY_SWITCH:
		strcpy(bufstr, "Switch"); 
		break;
	case HLID_ROUTE_BY_TIER:
		strcpy(bufstr, "Tier"); 
		break;
	default:
		return;
		break;
	}

	IB_LOG_INFINI_INFO_FMT(__func__, " ");
	IB_LOG_INFINI_INFO_FMT(__func__, " ");
	IB_LOG_INFINI_INFO_FMT(__func__, "Dump All HLIDS (%s Topology %d-Tier %s HLID format) Total Nodes %d",
		 topoName, topop->maxTier, bufstr, topop->num_nodes);
	IB_LOG_INFINI_INFO_FMT(__func__, "Dump Switch HLIDs - Total Switches %d",
		topop->num_sws);
	for_all_switch_nodes(topop, nodep) {
		for_all_sma_ports(nodep, smaportp) {
			if (!sm_valid_port(smaportp) || (smaportp->state <= IB_PORT_DOWN))
				continue;

			lid = sm_routing_func_fattree_get_hierarchical_lid(topop, nodep, smaportp);
			if (lid != STL_LID_RESERVED)
				(void)sm_dump_node_port_hlid(topop, nodep, lid);
		}
	}

	IB_LOG_INFINI_INFO_FMT(__func__, " ");
	IB_LOG_INFINI_INFO_FMT(__func__, "Dump HFI Ports HLIDs - Total HFI ports %d",
		topop->num_endports);
	for_all_ca_nodes(topop, nodep) {
		for_all_sma_ports(nodep, smaportp) {
			if (!sm_valid_port(smaportp) || (smaportp->state <= IB_PORT_DOWN))
				continue;

			lid = sm_routing_func_fattree_get_hierarchical_lid(topop, nodep, smaportp);
			if (lid != STL_LID_RESERVED)
				(void)sm_dump_node_port_hlid(topop, nodep, lid);
		}
	}
}

static void
validate_all_nodes_hlids(Topology_t * topop, char *topoName)
{
	Status_t status = VSTATUS_OK;
	Node_t *nodep, *expectedNodep;
	Port_t* smaportp, *expectedPortp;
	STL_LID lid, expectedLid;
	char bufstr[10];

	if (topology_passcount == 0 || topop->maxTier < 1 || topop->maxTier > 3)
		return;

	switch (topop->hlidRouteMethod) {
	case HLID_ROUTE_BY_GROUP:
		strcpy(bufstr, "Group"); 
		break;
	case HLID_ROUTE_BY_SWITCH:
		strcpy(bufstr, "Switch"); 
		break;
	case HLID_ROUTE_BY_TIER:
		strcpy(bufstr, "Tier"); 
		break;
	default:
		return;
		break;
	}

	IB_LOG_INFINI_INFO_FMT(__func__, " ");
	IB_LOG_INFINI_INFO_FMT(__func__, " ");
	IB_LOG_INFINI_INFO_FMT(__func__, "Validate All HLIDS (%s Topology %d-Tier %s HLID format) Total Nodes %d",
		 topoName, topop->maxTier, bufstr, topop->num_nodes);
	IB_LOG_INFINI_INFO_FMT(__func__, "Validate Switch HLIDs - Total Switches %d",
		topop->num_sws);

	for_all_switch_nodes(topop, nodep) {
		// Try to find the node in the old topology.
		expectedNodep = get_group_expected_node(nodep);

		for_all_sma_ports(nodep, smaportp) {
			if (!sm_valid_port(smaportp) || (smaportp->state <= IB_PORT_DOWN))
				continue;

			lid = sm_routing_func_fattree_get_hierarchical_lid(topop, nodep, smaportp);
			if (lid != STL_LID_RESERVED) {
				if (expectedNodep) {
					expectedPortp = sm_get_port(expectedNodep, 0);

					if (!sm_valid_port(expectedPortp)) {
						IB_LOG_WARN_FMT(__func__, "HLID validation failure: Failed to get Port 0 of switch %s ",
							sm_nodeDescString(nodep));
					} else {
						expectedLid = sm_routing_func_fattree_get_hierarchical_lid(&old_topology, expectedNodep, expectedPortp);

						if (lid != expectedLid) {
							status = VSTATUS_MISMATCH;
							IB_LOG_WARN_FMT(__func__, "HLID validation failure: switch %s HLID 0x%x, expected %s HLID 0x%x",
								sm_nodeDescString(nodep), lid,  sm_nodeDescString(expectedNodep), expectedLid);	
							(void)sm_dump_node_port_hlid(topop, nodep, lid);
							(void)sm_dump_node_port_hlid(&old_topology, expectedNodep, expectedLid);
						}
					}
				}
			}
		}
	}
	
	if (status == VSTATUS_OK)
		IB_LOG_INFINI_INFO_FMT(__func__, "Validation of switch HLIDs successful.");

	status = VSTATUS_OK;

	IB_LOG_INFINI_INFO_FMT(__func__, " ");
	IB_LOG_INFINI_INFO_FMT(__func__, "Validate HFI Ports HLIDs - Total HFI ports %d",
		topop->num_endports);

	for_all_ca_nodes(topop, nodep) {
		// Try to find the node in the old topology.
		expectedNodep = get_group_expected_node(nodep);

		for_all_sma_ports(nodep, smaportp) {
			if (!sm_valid_port(smaportp) || (smaportp->state <= IB_PORT_DOWN))
				continue;

			lid = sm_routing_func_fattree_get_hierarchical_lid(topop, nodep, smaportp);
			if (lid != STL_LID_RESERVED) {
				if (expectedNodep) {
					expectedPortp = sm_get_port(expectedNodep, smaportp->index);

					if (!sm_valid_port(expectedPortp)) {
						IB_LOG_WARN_FMT(__func__, "HLID validation failure: Failed to get "FMT_STL_PORT" of node %s ",
							STL_PORT_PRINTARGS(smaportp), sm_nodeDescString(nodep));
					} else {
						expectedLid = sm_routing_func_fattree_get_hierarchical_lid(&old_topology, expectedNodep, expectedPortp);

						if (lid != expectedLid) {
							status = VSTATUS_MISMATCH;
							IB_LOG_WARN_FMT(__func__, "HLID validation failure: node %s "FMT_STL_PORT" HLID 0x%x, expected  %s "FMT_STL_PORT" HLID 0x%x",
								sm_nodeDescString(nodep), STL_PORT_PRINTARGS(smaportp), lid,
								sm_nodeDescString(expectedNodep), STL_PORT_PRINTARGS(expectedPortp), expectedLid);
							(void)sm_dump_node_port_hlid(topop, nodep, lid);
							(void)sm_dump_node_port_hlid(&old_topology, expectedNodep, expectedLid);
						}
					}
				}
			}
		}
	}

	if (status == VSTATUS_OK)
		IB_LOG_INFINI_INFO_FMT(__func__, "Validation of HFI port HLIDs successful.");
}

void
debug_print_hft(FILE *file, STL_HFT_DATA *hft) {
	int address, i, b, totalBlocks;

	if (hft->TableType == STL_HFT_TABLE_CONTROL_DATA) {
		fprintf(file,"\nAtTargetMask: %x",
				hft->Hft.TableControl->AtTargetMask);
		fprintf(file,"\nAtTargetCompare: %x",
				hft->Hft.TableControl->AtTargetCompare);
		fprintf(file,"\nTableSelect1 Mask/Shift: %x %x",
				hft->Hft.TableControl->TableSelect.DSelect1.Mask, hft->Hft.TableControl->TableSelect.DSelect1.Shift);
		fprintf(file,"\nTableSelect2 Mask/Shift: %x %x",
				hft->Hft.TableControl->TableSelect.DSelect2.Mask, hft->Hft.TableControl->TableSelect.DSelect2.Shift);
		fprintf(file,"\nTableSelectHash Mask/Shift: %lx %x",
				hft->Hft.TableControl->TableSelect.HashRand.Mask, hft->Hft.TableControl->TableSelect.HashRand.Shift);
		fprintf(file,"\nTableSelectAdaptive1 Mask/Shift: %x %x",
				hft->Hft.TableControl->TableSelectAdaptive.DSelect1.Mask, hft->Hft.TableControl->TableSelectAdaptive.DSelect1.Shift);
		fprintf(file,"\nTableSelectAdaptive2 Mask/Shift: %x %x",
				hft->Hft.TableControl->TableSelectAdaptive.DSelect2.Mask, hft->Hft.TableControl->TableSelectAdaptive.DSelect2.Shift);
		fprintf(file,"\nTableSelectRand Mask/Shift: %lx %x",
				hft->Hft.TableControl->TableSelectAdaptive.HashRand.Mask, hft->Hft.TableControl->TableSelectAdaptive.HashRand.Shift);
		fprintf(file,"\nOportSelect1 Mask/Shift: %x %x",
				hft->Hft.TableControl->OportSelect.DSelect1.Mask, hft->Hft.TableControl->OportSelect.DSelect1.Shift);
		fprintf(file,"\nOportSelect2 Mask/Shift: %x %x",
				hft->Hft.TableControl->OportSelect.DSelect2.Mask, hft->Hft.TableControl->OportSelect.DSelect2.Shift);
		fprintf(file,"\nOportSelectHash Mask/Shift: %lx %x",
				hft->Hft.TableControl->OportSelect.HashRand.Mask, hft->Hft.TableControl->OportSelect.HashRand.Shift);
		fprintf(file,"\nOportSelectAdaptive1 Mask/Shift: %x %x",
				hft->Hft.TableControl->OportSelectAdaptive.DSelect1.Mask, hft->Hft.TableControl->OportSelectAdaptive.DSelect1.Shift);
		fprintf(file,"\nOportSelectAdaptive2 Mask/Shift: %x %x",
				hft->Hft.TableControl->OportSelectAdaptive.DSelect2.Mask, hft->Hft.TableControl->OportSelectAdaptive.DSelect2.Shift);
		fprintf(file,"\nOportSelectRand Mask/Shift: %lx %x",
				hft->Hft.TableControl->OportSelectAdaptive.HashRand.Mask, hft->Hft.TableControl->OportSelectAdaptive.HashRand.Shift);

	} else if (hft->TableType == STL_HFT_ROUTE_DATA) {
		totalBlocks = STL_HFT_BLOCKS(hft->TableSize, OPORTS_PER_BLOCK);
		for (b=0; b<totalBlocks; b++) {
			for(address=0; address < 8; address++) {
				if (hft->Hft.Routes[b].Oports[address*8].s.Xbit)
					fprintf(file,"\n%u: X", b*8+address);
				else if (hft->Hft.Routes[b].Oports[address*8].s.PortNum == 0x7f)
					fprintf(file,"\n%u: -", b*8+address);
				else
					fprintf(file,"\n%u: %d", b*8+address, hft->Hft.Routes[b].Oports[address*8].s.PortNum);

				for(i=1;i<8;i++) {
					if (hft->Hft.Routes[b].Oports[address*8+i].s.Xbit) {
						fprintf(file,",X");
						if (hft->Hft.Routes[b].Oports[address*8+i].s.PortNum != 0x7f)
							fprintf(file,"%d",hft->Hft.Routes[b].Oports[address*8+i].s.PortNum);
					} else if (hft->Hft.Routes[b].Oports[address*8+i].s.PortNum == 0x7f) {
						fprintf(file,",-");
					} else {
						fprintf(file,",%d",hft->Hft.Routes[b].Oports[address*8+i].s.PortNum);
					}
				}
			}
		}
	}
	fprintf(file,"\n");
}
