"""Deterministic, fail-closed prescription check. No ROS or database imports.

Assumption: for drugs in the catalog, the interaction list is treated as
complete. That holds only for this simulation and its curated set.
"""
from dataclasses import dataclass


@dataclass(frozen=True)
class Decision:
    approved: bool
    reason: str
    box_id: str = ""
    tag_id: int = -1


def _norm(text):
    return text.strip().lower().replace(" ", "_")


def _block(reason):
    return Decision(False, reason)


def _conflict(drug, active, allergies, catalog):
    """Return why this candidate is unsafe, or None."""
    drugs = {d["name"]: d for d in catalog["drugs"]}
    name, classes = drug["name"], set(drug["classes"])
    for allergy in allergies:
        if allergy == name or allergy in classes:
            return f"{name}: allergy to {allergy}"
    for med in active:
        if med == name:
            return f"{name}: already taking it (duplicate)"
        shared = classes & set(drugs[med]["classes"]) & set(catalog["duplicate_classes"])
        if shared:
            return f"{name}: same class as {med} ({', '.join(sorted(shared))})"
        for i in catalog["interactions"]:
            if {i["a"], i["b"]} == {name, med}:
                return f"{name} with {med}: {i['reason']}"
        if "|".join(sorted((name, med))) not in catalog.get("reviewed_clear", ()):
            return f"{name} with {med}: never reviewed"
    return None


def verify(symptom, active_medications, allergies, history_confirmed, catalog):
    if not history_confirmed:
        return _block("medication and allergy history not confirmed")
    if not catalog or not catalog.get("drugs"):
        return _block("knowledge base unavailable")

    symptom = _norm(symptom)
    active = [_norm(m) for m in active_medications]
    allergies = [_norm(a) for a in allergies]
    names = {d["name"] for d in catalog["drugs"]}
    classes = {c for d in catalog["drugs"] for c in d["classes"]}

    unknown = [m for m in active if m not in names]
    if unknown:
        return _block(f"unknown medication(s): {unknown}")
    known_allergies = names | classes | set(catalog["known_allergies"])
    unknown = [a for a in allergies if a not in known_allergies]
    if unknown:
        return _block(f"unknown allergy: {unknown}")

    candidates = sorted(
        (d for d in catalog["drugs"] if symptom in d["treats"] and d["box_id"]),
        key=lambda d: d["box_id"])
    if not candidates:
        return _block(f"no stocked drug for symptom '{symptom}'")

    reasons = []
    for drug in candidates:
        why = _conflict(drug, active, allergies, catalog)
        if why is None:
            return Decision(True, f"approved {drug['name']}", drug["box_id"], drug["tag_id"])
        reasons.append(why)
    return _block("; ".join(reasons))
