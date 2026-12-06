"""The FAQ and the manual follow Safety.md: in REMOTE a blind or stale scan allows no motion."""

from __future__ import annotations

from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DOCS = ROOT / 'docs'
FAQ = (DOCS / 'guide' / 'FAQ.md').read_text(encoding='utf-8')
MANUAL = DOCS / 'manual'
CONTROL = (MANUAL / 'chapters' / 'control.tex').read_text(encoding='utf-8')
TRACE = (MANUAL / 'chapters' / 'traceability.tex').read_text(encoding='utf-8')
PARAMS = (MANUAL / 'generated' / 'params_control.tex').read_text(encoding='utf-8')


def flat(text: str) -> str:
    """Return the text with every run of white space as one space."""
    return ' '.join(text.split())


def between(text: str, start: str, end: str) -> str:
    """Return the text from start up to the next end."""
    return text.split(start, 1)[1].split(end, 1)[0]


def test_faq_covered_lidar_allows_no_motion_in_remote():
    answer = flat(between(FAQ, '**Why does the robot stop when the LiDAR is covered?**', '**'))
    assert 'a fully blind or stale scan allows no motion at all' in answer
    assert '`field.in_remote`' in answer and '`field.remote_degraded_speed`' in answer
    assert 'allows only a creep speed in REMOTE' not in answer


def test_manual_remote_item_matches_the_guide():
    section = flat(between(CONTROL, 'subsection{Scan validation and degraded sensing}', 'section'))
    assert 'turns in place only while no corner of the body swings into such a sector' in section
    assert 'a stale or fully blind scan allows no motion at all' in section.lower()
    assert r'\param{field.in_remote}' in section
    assert r'\texttt{control\_mux: remote obstacle avoidance}' in section


def test_manual_does_not_claim_every_mux_parameter_is_read_only():
    text = flat(CONTROL)
    assert 'All parameters of the mux are read-only at runtime' not in text
    assert 'Safety parameters are read-only at runtime' not in text


def test_generated_table_marks_field_in_remote_live():
    line = next(x for x in PARAMS.splitlines() if x.startswith(r'\code{field.in_remote}'))
    assert r'$^\dagger$' not in line
    assert 'REMOTE obstacle avoidance' in line


def test_no_doc_cites_a_remote_creep_on_a_blind_scan_as_evidence():
    assert 'creep in REMOTE' not in flat(CONTROL)
    assert 'test_stale_scan_stops_auto_and_remote' in TRACE
    assert 'test_avoidance_off_is_a_lasting_warning_and_every_change_is_logged' in TRACE
