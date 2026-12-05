"""Give each checkout a stable, distinct Antioch project identity."""

import argparse
from pathlib import Path
from uuid import uuid4

ROOT = Path(__file__).resolve().parents[1]


def main():
    target = ROOT / "antioch.yaml"
    if target.exists():
        print(f"Keeping existing {target}")
        return
    parser = argparse.ArgumentParser()
    parser.add_argument("organization_id", help="Your Antioch organization ID")
    org = parser.parse_args().organization_id
    if not org.startswith("org_") or not org[4:].isalnum():
        parser.error("expected org_ followed by letters and digits")
    template = (ROOT / "antioch.example.yaml").read_text().replace("YOUR_ORGANIZATION_ID", org)
    with target.open("x") as file:
        file.write(template.replace("phantomx-REPLACE-WITH-UNIQUE-ID", f"phantomx-{uuid4().hex}"))
    print(f"Created {target}; keep this file for subsequent runs (do not commit it).")


if __name__ == "__main__":
    main()
