import pytest

from swole.scorer import M_PER_IN, Calibration, RepMetrics, Rules, reference_calibration, score_rep


def ref(top_in=16.0, bottom_in=0.0, stop=0.5, neg=2.0):
    return RepMetrics(top_m=top_in * M_PER_IN, bottom_m=bottom_in * M_PER_IN, top_stop_s=stop, neg_s=neg)


# Reference set: travel 16.0-16.4 in, negatives 2.0-2.2 s
REFS = [ref(16.0, 0.0, 0.5, 2.0), ref(16.3, 0.1, 0.6, 2.2), ref(16.6, 0.2, 0.55, 2.1),
        ref(16.1, 0.0, 0.5, 2.0), ref(16.4, 0.1, 0.6, 2.2)]
CAL = reference_calibration(REFS)


def grade(**kw):
    return score_rep(ref(**kw), CAL).grade


def test_reference_targets_come_from_the_reference_reps():
    assert CAL.rom_m == pytest.approx(16.0 * M_PER_IN)        # shortest reference travel
    assert CAL.neg_s == pytest.approx(2.0)                    # shortest reference negative
    assert CAL.used == [0, 1, 2, 3, 4] and CAL.warnings == []


def test_good_slack_is_the_reference_spread_but_at_least_sensor_precision():
    assert CAL.rom_tol_m == pytest.approx(0.5 * M_PER_IN)     # spread 0.4 in < 0.5 in precision
    assert CAL.neg_tol_s == pytest.approx(0.2)                # spread 0.2 s > 0.05 s precision
    wide = reference_calibration([ref(15.0), ref(16.0), ref(17.0)])
    assert wide.rom_tol_m == pytest.approx(2.0 * M_PER_IN)


@pytest.mark.parametrize("kw,expected", [
    (dict(), "GOOD"),                                  # a typical reference rep
    (dict(top_in=15.6), "GOOD"),                       # within the slack
    (dict(neg=1.85), "GOOD"),
    (dict(stop=0.0), "GOOD"),                          # no pause at the top: not required
    (dict(top_in=20, bottom_in=-3, neg=4), "GOOD"),    # more than the reference: never penalized
    (dict(top_in=14.0), "DECENT"),                     # 87% of the reference travel
    (dict(neg=1.6), "DECENT"),                         # 80% of the reference negative
    (dict(top_in=11.0), "BAD"),                        # < 75% of the travel
    (dict(neg=1.4), "BAD"),                            # 70% of the reference negative
])
def test_grades_relative_to_reference(kw, expected):
    assert grade(**kw) == expected


def test_only_travel_counts_not_absolute_height():
    # the height track drifted 10 in up / 20 in down - the rep still travelled 16 in
    assert grade(top_in=26.0, bottom_in=10.0) == "GOOD"
    assert grade(top_in=-4.0, bottom_in=-20.0) == "GOOD"
    # and a short rep is short wherever it sits
    s = score_rep(ref(top_in=30.0, bottom_in=19.0), CAL)
    assert s.rom_in == pytest.approx(11.0) and s.rom_short_in == pytest.approx(5.0)
    assert s.grade == "BAD"


def test_same_rep_grades_differently_against_a_different_reference():
    rep = ref(top_in=10.0, neg=1.2)
    small_ref = reference_calibration([ref(top_in=10.0, neg=1.2)] * 5)
    assert score_rep(rep, small_ref).grade == "GOOD"
    assert score_rep(rep, CAL).grade == "BAD"


def test_decent_fraction_is_configurable():
    assert score_rep(ref(neg=1.4), CAL, Rules(decent_frac=0.6)).grade == "DECENT"


def test_reasons_explain_failures():
    s = score_rep(ref(top_in=14.0, neg=1.2), CAL)
    text = " ".join(s.reasons)
    assert "range 14.0 in" in text and "negative" in text and "pause" not in text
    assert s.rom_short_in == pytest.approx(2.0)


def test_calibration_without_timing_only_judges_range():
    cal = Calibration(rom_m=0.40)
    assert score_rep(RepMetrics(0.40, 0.0, 0.0, 0.1), cal).grade == "GOOD"


# ---- reference consistency ------------------------------------------------------------

def test_fluke_reference_rep_is_ignored_for_range():
    # rep 3 stopped 5 in short - it must not shrink the target
    cal = reference_calibration([ref(16.0), ref(16.2), ref(11.0), ref(15.9), ref(16.1)])
    assert cal.used == [0, 1, 3, 4]
    assert cal.rom_m == pytest.approx(15.9 * M_PER_IN)
    assert any("reference rep 3 ignored" in w for w in cal.warnings)


def test_drifting_reference_reps_still_agree():
    # the track drifted 1 in per rep, but every reference rep travelled ~16 in
    cal = reference_calibration([ref(16.0 + k, float(k)) for k in range(5)])
    assert cal.used == [0, 1, 2, 3, 4]
    assert cal.rom_m == pytest.approx(16.0 * M_PER_IN)


def test_fluke_reference_timing_is_ignored():
    # one rushed negative must not lower the bar for the set
    cal = reference_calibration([ref(neg=2.0), ref(neg=2.1), ref(neg=0.6), ref(neg=2.2), ref(neg=2.0)])
    assert cal.neg_s == pytest.approx(2.0)
    assert any("rep 3 negative" in w for w in cal.warnings)


def test_reference_reps_all_over_the_place_are_flagged():
    cal = reference_calibration([ref(5.0), ref(30.0), ref(12.0), ref(20.0), ref(8.0)])
    assert cal.rom_m > 0
    assert any("unreliable" in w for w in cal.warnings)
