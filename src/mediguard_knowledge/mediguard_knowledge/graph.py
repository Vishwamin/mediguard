"""Neo4j seeding and loading. The driver is imported only when used."""
import json
import os
import sys


def connect():
    from neo4j import GraphDatabase
    return GraphDatabase.driver(
        os.environ.get("NEO4J_URI", "bolt://localhost:7687"),
        auth=("neo4j", os.environ["NEO4J_PASSWORD"]),
        connection_timeout=2.0, max_transaction_retry_time=2.0)


def seed(driver, catalog):
    """Replace the MediGuard graph in a single transaction."""
    def work(tx):
        tx.run("MATCH (n) WHERE n:Drug OR n:Symptom OR n:Meta DETACH DELETE n")
        tx.run("CREATE (:Meta {duplicate_classes: $d, known_allergies: $a, reviewed_clear: $rc, "
               "drug_count: $n, interaction_count: $i})",
               d=catalog["duplicate_classes"], a=catalog["known_allergies"],
               rc=sorted(catalog.get("reviewed_clear", {})),
               n=len(catalog["drugs"]), i=len(catalog["interactions"]))
        for drug in catalog["drugs"]:
            props = {k: v for k, v in drug.items() if k != "treats" and v is not None}
            tx.run("CREATE (d:Drug) SET d = $p", p=props)
            for s in drug["treats"]:
                tx.run("MATCH (d:Drug {name: $n}) MERGE (s:Symptom {name: $s}) "
                       "MERGE (s)-[:TREATED_BY]->(d)", n=drug["name"], s=s)
        for i in catalog["interactions"]:
            tx.run("MATCH (a:Drug {name: $a}), (b:Drug {name: $b}) "
                   "CREATE (a)-[:CONTRAINDICATED_WITH {reason: $reason, "
                   "source: $source, verified: $verified}]->(b)", **i)
    with driver.session() as session:
        session.execute_write(work)


def load(driver):
    """Read the whole catalog; raise if the graph looks incomplete."""
    def work(tx):
        meta = tx.run("MATCH (m:Meta) RETURN m").single(strict=True)["m"]
        drugs = []
        for r in tx.run("MATCH (d:Drug) OPTIONAL MATCH (s:Symptom)-[:TREATED_BY]->(d) "
                        "RETURN d, collect(s.name) AS treats"):
            d = dict(r["d"])
            for key in ("box_id", "tag_id", "slot"):
                d.setdefault(key, None)
            d.setdefault("classes", [])
            d["treats"] = r["treats"]
            drugs.append(d)
        inter = [r.data() for r in tx.run(
            "MATCH (a:Drug)-[c:CONTRAINDICATED_WITH]->(b:Drug) "
            "RETURN a.name AS a, b.name AS b, c.reason AS reason")]
        if len(drugs) != meta["drug_count"] or len(inter) != meta["interaction_count"]:
            raise RuntimeError("graph is incomplete")
        return {"drugs": drugs, "interactions": inter,
                "duplicate_classes": list(meta["duplicate_classes"]),
                "known_allergies": list(meta["known_allergies"]),
                "reviewed_clear": list(meta.get("reviewed_clear", []))}
    with driver.session() as session:
        return session.execute_read(work)


def seed_main():
    if len(sys.argv) != 2:
        sys.exit("usage: seed_graph path/to/catalog.json")
    with open(sys.argv[1]) as f:
        catalog = json.load(f)
    with connect() as driver:
        seed(driver, catalog)
    print(f"seeded {len(catalog['drugs'])} drugs")
