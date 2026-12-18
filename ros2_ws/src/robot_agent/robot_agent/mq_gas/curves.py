"""Datasheet-digitized sensitivity curves for MQ-2 / MQ-135.

Source notes
------------
MQ-2 (Hanwei TECHNICAL DATA MQ-2): log-log Rs/R0 vs ppm; Fig.3 conditions
Temp 20 °C, RH 65 %, O2 21 %, RL=5 kΩ. R0 on that chart is sensor resistance
at 1000 ppm H2 in air (not clean-air Rs). Clean-air Rs/R0 is ≈ 9.8 on the same
figure. Gas lines below are digitized readings of that printed chart (Mokxi /
community cross-check); they are ESTIMATES, not lab-certified coefficients.

MQ-135 (Winsen/Hanwei family): CO2 sensitivity line is commonly digitized as a
power law relative to clean-air R0. The resulting ppm is a **CO2-equivalent
proxy from the MQ-135 curve**, not NDIR CO2 and not AQI.

Do not treat these numbers as validated alert thresholds. Field calibration of
R0 (and preferably RL) is mandatory before trusting ppm.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class PowerLawCurve:
    """Rs/R0 = ratio_at_ref * (ppm / ref_ppm) ** slope  →  invert for ppm."""

    gas: str
    ref_ppm: float
    ratio_at_ref: float
    slope: float
    ppm_min: float
    ppm_max: float
    provenance: str

    def ppm_from_ratio(self, ratio: float) -> float | None:
        """In-band ppm only. Out-of-band returns None (caller classifies BELOW/OUT_OF_RANGE)."""
        if ratio <= 0 or self.slope == 0:
            return None
        ppm = self.ref_ppm * (ratio / self.ratio_at_ref) ** (1.0 / self.slope)
        if not (self.ppm_min <= ppm <= self.ppm_max):
            return None
        return ppm


# Hanwei MQ-2 Fig.3 digitization (ratio at 200 ppm + slope on log-log paper).
MQ2_CURVES = {
    'SMOKE': PowerLawCurve(
        gas='SMOKE', ref_ppm=200.0, ratio_at_ref=3.4, slope=-0.44,
        ppm_min=200.0, ppm_max=10000.0,
        provenance='hanwei-mq2-fig3-digitized-smoke'),
    'LPG': PowerLawCurve(
        gas='LPG', ref_ppm=200.0, ratio_at_ref=1.6, slope=-0.47,
        ppm_min=200.0, ppm_max=10000.0,
        provenance='hanwei-mq2-fig3-digitized-lpg'),
    'H2': PowerLawCurve(
        gas='H2', ref_ppm=200.0, ratio_at_ref=2.1, slope=-0.47,
        ppm_min=300.0, ppm_max=10000.0,
        provenance='hanwei-mq2-fig3-digitized-h2'),
    'CO': PowerLawCurve(
        gas='CO', ref_ppm=200.0, ratio_at_ref=5.2, slope=-0.34,
        ppm_min=100.0, ppm_max=10000.0,
        provenance='hanwei-mq2-fig3-digitized-co'),
}

# MQ-135: Winsen-style clean-air R0; CO2 line as CO2_EQ proxy only.
# Form: ppm = a * (Rs/R0) ** b  (common MQSensorsLib digitization).
@dataclass(frozen=True)
class ScaleExponentCurve:
    gas: str
    scale: float
    exponent: float
    ppm_min: float
    ppm_max: float
    provenance: str

    def ppm_from_ratio(self, ratio: float) -> float | None:
        if ratio <= 0:
            return None
        ppm = self.scale * (ratio ** self.exponent)
        if not (self.ppm_min <= ppm <= self.ppm_max):
            return None
        return ppm


# Fit log(ppm) against log(Rs/R0) using the approximate propane points
# (300, .20), (1000, .095), (5000, .028), (10000, .017) from Winsen Fig. 3.
# R0 is the resistance in clean air. Verify against reference gas before enabling alerts.
PROPANE_CURVE = ScaleExponentCurve(
    gas='PROPANE_EQ', scale=33.352876, exponent=-1.404454,
    ppm_min=300.0, ppm_max=10000.0, provenance='Winsen MQ-2 Fig. 3 typical propane response',
)


MQ135_CURVES = {
    'CO2_EQ': ScaleExponentCurve(
        gas='CO2_EQ', scale=110.47, exponent=-2.862,
        ppm_min=10.0, ppm_max=10000.0,
        provenance='winsen-mq135-co2-digitized-mqlib'),
    'NH3': ScaleExponentCurve(
        gas='NH3', scale=102.2, exponent=-2.473,
        ppm_min=10.0, ppm_max=300.0,
        provenance='winsen-mq135-nh3-digitized-mqlib'),
}

# Clean-air Rs/R0 on Hanwei MQ-2 Fig.3 when R0 is defined at 1000 ppm H2.
MQ2_CLEAN_AIR_RS_OVER_R0 = 9.8
