#!/usr/bin/env python3
"""Generate and check the CycloneDDS XML that pins one interface for one domain.

The simulation diagnostic harness uses this to keep DDS traffic on loopback.  It is a
small standalone tool so the harness does not depend on the publisher instrumentation
that was used to find the cause.

Usage:
  dds_config.py --iface lo --domain 0 --out /path/dds_cyclonedds.xml

Prints one JSON object: status, iface, domain_id, xml and, when --out is given, path
and sha256.  Exit code is 0 on success and 2 on any refusal.
"""

import argparse
import hashlib
import json
import os
import re
import sys

DDS_NS = "https://cdds.io/config"
DDS_IFACE_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_.:@-]{0,14}$")
DDS_MAX_DOMAIN = 232


def die(message, code=2):
    sys.stderr.write("error: %s\n" % message)
    raise SystemExit(code)


def sha256_file(path):
    digest = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def dds_config_text(iface, domain):
    """Deterministic CycloneDDS XML that pins one network interface for one domain."""
    return (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<CycloneDDS xmlns="%s">\n'
        '  <Domain id="%d">\n'
        '    <General>\n'
        '      <Interfaces>\n'
        '        <NetworkInterface name="%s"/>\n'
        '      </Interfaces>\n'
        '    </General>\n'
        '  </Domain>\n'
        '</CycloneDDS>\n' % (DDS_NS, domain, iface)
    )


def dds_config_problems(text, iface, domain):
    """Parse the XML and assert that it pins exactly this interface for this domain."""
    import xml.etree.ElementTree as ET  # noqa: PLC0415 - only used on this path

    def local(tag):
        return tag.rsplit("}", 1)[-1]

    try:
        root = ET.fromstring(text)
    except ET.ParseError as exc:
        return ["XML is not well formed: %s" % exc]
    problems = []
    if local(root.tag) != "CycloneDDS":
        problems.append("root element is %r, not CycloneDDS" % local(root.tag))
    domains = [child for child in root if local(child.tag) == "Domain"]
    if len(domains) != 1:
        problems.append("expected exactly one Domain element, found %d" % len(domains))
        return problems
    if domains[0].get("id") != str(domain):
        problems.append("Domain id is %r, expected %r" % (domains[0].get("id"), str(domain)))
    interfaces = [node for node in root.iter() if local(node.tag) == "Interfaces"]
    if len(interfaces) != 1:
        problems.append("expected exactly one Interfaces element, found %d" % len(interfaces))
    names = [node.get("name") for node in root.iter()
             if local(node.tag) == "NetworkInterface"]
    if names != [iface]:
        problems.append("NetworkInterface names are %r, expected [%r]" % (names, iface))
    return problems


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--iface", required=True)
    parser.add_argument("--domain", type=int, required=True)
    parser.add_argument("--out")
    args = parser.parse_args(argv)

    if not DDS_IFACE_RE.fullmatch(args.iface or ""):
        die("invalid interface name %r: use 1-15 characters from [A-Za-z0-9_.:@-], "
            "starting with a letter or digit" % (args.iface,), 2)
    if args.domain < 0 or args.domain > DDS_MAX_DOMAIN:
        die("domain id must be 0..%d, got %d" % (DDS_MAX_DOMAIN, args.domain), 2)
    text = dds_config_text(args.iface, args.domain)
    problems = dds_config_problems(text, args.iface, args.domain)
    if problems:
        die("generated CycloneDDS XML is invalid: %s" % "; ".join(problems), 2)
    result = {"status": "OK", "iface": args.iface, "domain_id": args.domain, "xml": text}
    if args.out:
        try:
            with open(args.out, "w", encoding="utf-8") as f:
                f.write(text)
        except OSError as exc:
            die("cannot write %s: %s" % (args.out, exc), 2)
        result["path"] = os.path.abspath(args.out)
        result["sha256"] = sha256_file(args.out)
    print(json.dumps(result, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
