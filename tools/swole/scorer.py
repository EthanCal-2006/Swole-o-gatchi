"""Rep grading. Pure functions, no hardware or numpy needed.

The lifter's REFERENCE reps are the only standard of quality - there are no fixed
inch or second thresholds. From the reference reps we take:

  range of motion : the shortest consistent reference TRAVEL (top minus bottom of the
                    same rep). Only each rep's own travel is compared, never absolute
                    heights, so slow drift of the height track can't affect grades.
  negative        : the shortest consistent reference negative

A pause at the top is measured and reported but is NOT required for any grade.

A working rep is
  GOOD   if it matches the reference on every measure, allowing only as much slack
         as the reference reps themselves varied (their spread - but never less than
         the tracker's measurement precision),
  DECENT if it reaches at least `decent_frac` of the reference on every measure,
  BAD    otherwise.

Doing MORE than the reference (more travel, a slower negative) is never penalized.
"""
from __future__ import annotations

from dataclasses import dataclass, field

M_PER_IN = 0.0254


@dataclass
class Rules:
    decent_frac: float = 0.75        # DECENT: at least this fraction of the reference on every measure
    ref_outlier_frac: float = 0.25   # a reference rep further than this fraction from the median
                                     # of the reference reps is a fluke and is ignored
    # Measurement precision of the tracker - NOT a quality standard. GOOD slack is never
    # smaller than what the sensor can actually resolve, so a rep identical to the
    # reference isn't marked down for tracking noise.
    height_precision_in: float = 0.5
    time_precision_s: float = 0.05

    @classmethod
    def from_dict(cls, d: dict) -> "Rules":
        known = {k: v for k, v in d.items() if k in cls.__dataclass_fields__}
        return cls(**known)


@dataclass
class Calibration:
    """The reference: what a quality rep looks like for this lifter, set and weight."""
    rom_m: float                     # reference travel, top to bottom
    neg_s: float = 0.0               # reference negative (0 = no requirement)
    # how much the reference reps varied - the slack a GOOD rep is allowed
    rom_tol_m: float = 0.0
    neg_tol_s: float = 0.0
    rom_band: tuple[float, float] | None = None      # (shortest, longest) consistent reference travel
    used: list[int] = field(default_factory=list)    # reference reps that defined the travel
    warnings: list[str] = field(default_factory=list)


@dataclass
class RepMetrics:
    top_m: float        # highest point of the rep
    bottom_m: float     # lowest point of the rep
    top_stop_s: float   # how long the weight was still at the top (reported, not graded)
    neg_s: float        # negative (top -> bottom) duration

    @property
    def rom_m(self) -> float:
        return self.top_m - self.bottom_m


@dataclass
class RepScore:
    grade: str                      # "GOOD" | "DECENT" | "BAD"
    rom_in: float                   # this rep's travel
    rom_short_in: float             # how far short of the reference travel (0 if not short)
    reasons: list[str] = field(default_factory=list)   # why it wasn't GOOD


def _ratio(value: float, ref: float) -> float:
    return value / ref if ref > 0 else float("inf")


def score_rep(m: RepMetrics, cal: Calibration, rules: Rules | None = None) -> RepScore:
    rules = rules or Rules()
    rom = m.rom_m
    short = max(0.0, cal.rom_m - rom)

    rom_ok = short <= cal.rom_tol_m
    neg_ok = m.neg_s >= cal.neg_s - cal.neg_tol_s
    good = rom_ok and neg_ok

    f = rules.decent_frac
    decent = _ratio(rom, cal.rom_m) >= f and _ratio(m.neg_s, cal.neg_s) >= f

    reasons = []
    if not good:
        if not rom_ok:
            reasons.append(f"range {rom / M_PER_IN:.1f} in vs reference {cal.rom_m / M_PER_IN:.1f} in")
        if not neg_ok:
            reasons.append(f"negative {m.neg_s:.2f}s vs reference {cal.neg_s:.2f}s")

    grade = "GOOD" if good else ("DECENT" if decent else "BAD")
    return RepScore(grade=grade, rom_in=rom / M_PER_IN, rom_short_in=short / M_PER_IN,
                    reasons=reasons)


# ---- building the reference --------------------------------------------------------

def _median(xs: list[float]) -> float:
    s = sorted(xs)
    n = len(s)
    return s[n // 2] if n % 2 else 0.5 * (s[n // 2 - 1] + s[n // 2])


def _target(values: list[float], frac: float) -> tuple[float, float, list[int]]:
    """(smallest consistent value, spread of consistent values, indices of consistent values).

    Consistent = within frac of the median, so one sloppy reference rep can't lower the bar.
    """
    med = _median(values)
    keep = [i for i, v in enumerate(values) if abs(v - med) <= frac * abs(med)]
    if not keep:
        keep = list(range(len(values)))
    kept = [values[i] for i in keep]
    return min(kept), max(kept) - min(kept), keep


def reference_calibration(refs: list[RepMetrics], rules: Rules | None = None) -> Calibration:
    """Build the reference from the lifter's reference reps.

    Travel: the shortest consistent reference travel (top minus bottom of each rep).
    Negative: the shortest consistent reference negative. The spread of the consistent
    reps is the slack a GOOD rep gets.
    """
    rules = rules or Rules()
    if not refs:
        raise ValueError("need at least one reference rep")
    frac = rules.ref_outlier_frac
    roms = [m.rom_m for m in refs]
    rom, rom_spread, used = _target(roms, frac)
    warnings = []
    med = _median(roms)
    for i, m in enumerate(refs):
        if i not in used:
            warnings.append(f"reference rep {i + 1} ignored for range: travel {m.rom_m / M_PER_IN:.1f} in "
                            f"vs the others' {med / M_PER_IN:.1f} in")
    if len(used) < 3 and len(refs) >= 3:
        warnings.append(f"only {len(used)} of {len(refs)} reference reps had a consistent range - "
                        "the reference may be unreliable")

    negs = [m.neg_s for m in refs]
    neg, neg_spread, neg_used = _target(negs, frac)
    for i in range(len(refs)):
        if i not in neg_used:
            warnings.append(f"reference rep {i + 1} negative ({negs[i]:.2f}s) ignored: "
                            "inconsistent with the others")

    kept = [roms[i] for i in used]
    return Calibration(rom_m=rom, neg_s=neg,
                       rom_tol_m=max(rom_spread, rules.height_precision_in * M_PER_IN),
                       neg_tol_s=max(neg_spread, rules.time_precision_s),
                       rom_band=(min(kept), max(kept)), used=used, warnings=warnings)
