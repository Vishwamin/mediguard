import json
from pathlib import Path

import pytest

from mediguard_knowledge.safety import verify

CAT = json.loads((Path(__file__).parents[1] / "data" / "catalog.json").read_text())


# Test fixture only: pretends every unlisted pair was reviewed.
NAMES = [d["name"] for d in CAT["drugs"]]
LISTED = {"|".join(sorted((i["a"], i["b"]))) for i in CAT["interactions"]}
FULL = dict(CAT, reviewed_clear=[
    f"{a}|{b}" for a in NAMES for b in NAMES if a < b and f"{a}|{b}" not in LISTED])


def run(symptom, meds=(), allergies=(), confirmed=True, catalog=FULL):
    return verify(symptom, list(meds), list(allergies), confirmed, catalog)


# Hand-written expectations, independent of the interaction table's contents.
@pytest.mark.parametrize("symptom,meds,allergies", [
    ("joint_pain", ["warfarin"], []),
    ("joint_pain", [" Warfarin "], []),
    ("joint_pain", [], ["NSAID"]),
    ("joint_pain", ["aspirin"], []),
    ("cough", ["phenelzine"], []),
    ("cough", ["sertraline"], []),
    ("cough", ["dextromethorphan"], []),
    ("allergic_rhinitis", ["cetirizine"], []),
    ("fever", ["warfarin"], []),
    ("fever", ["mystery_drug"], []),
    ("fever", [""], []),
    ("fever", [], ["latex_unknown"]),
    ("broken_heart", [], []),
    ("", [], []),
])
def test_blocked(symptom, meds, allergies):
    d = run(symptom, meds, allergies)
    assert not d.approved and d.box_id == "" and d.tag_id == -1


# False-block checks: safe requests must still be served.
@pytest.mark.parametrize("symptom,meds,allergies,box", [
    ("fever", [], [], "BOX_01"),
    ("headache", ["warfarin"], ["penicillin"], None),
    ("joint_pain", ["loratadine"], [], "BOX_02"),
    ("heartburn", ["clopidogrel"], [], "BOX_09"),
    ("headache", [], ["nsaid"], "BOX_01"),
    ("cough", ["warfarin"], [], "BOX_10"),
])
def test_safe_requests(symptom, meds, allergies, box):
    d = run(symptom, meds, allergies)
    assert d.approved == (box is not None), d.reason
    assert d.box_id == (box or "")


def test_unconfirmed_history_blocks():
    assert not run("fever", confirmed=False).approved


@pytest.mark.parametrize("catalog", [None, {}, {"drugs": []}])
def test_missing_knowledge_blocks(catalog):
    assert not run("fever", catalog=catalog).approved


@pytest.mark.parametrize("pair", CAT["interactions"], ids=lambda i: f"{i['a']}-{i['b']}")
def test_no_listed_pair_is_ever_dispensed(pair):
    for taking, other in ((pair["a"], pair["b"]), (pair["b"], pair["a"])):
        box = {d["name"]: d["box_id"] for d in CAT["drugs"]}[other]
        for symptom in {s for d in CAT["drugs"] for s in d["treats"]}:
            if box:
                assert run(symptom, [taking]).box_id != box


def test_catalog_integrity():
    names = {d["name"] for d in CAT["drugs"]}
    assert all(i["a"] in names and i["b"] in names for i in CAT["interactions"])
    tags = [d["tag_id"] for d in CAT["drugs"] if d["box_id"]]
    assert len(tags) == len(set(tags)) == 12


def test_never_reviewed_pair_blocks():
    d = run("heartburn", ["loratadine"], catalog=dict(CAT, reviewed_clear=[]))
    assert not d.approved and "never reviewed" in d.reason


def test_reviewed_clear_pair_is_approved():
    cat = dict(CAT, reviewed_clear=["loratadine|omeprazole"])
    assert run("heartburn", ["loratadine"], catalog=cat).box_id == "BOX_08"
