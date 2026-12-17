"""Derive compute and viewer profiles without reconfiguring powered hardware."""
from pathlib import Path
import sys
import tempfile
import xml.etree.ElementTree as ET


def write_profile(source, target, workstation_ip=None):
    document = ET.parse(source)
    ns = '{http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles}'
    ET.register_namespace('', ns[1:-1])
    for transport in document.iter(ns + 'transport_descriptor'):
        if transport.findtext(ns + 'type') != 'UDPv4':
            continue
        # Hardware and the full headless course share a host (>32 participants).
        ports = transport.find(ns + 'maxInitialPeersRange')
        if ports is None:
            ports = ET.SubElement(transport, ns + 'maxInitialPeersRange')
        ports.text = str(max(64, int(ports.text or 0)))
        if workstation_ip and transport.find(ns + 'interfaceWhiteList') is None:
            allowed = ET.SubElement(transport, ns + 'interfaceWhiteList')
            ET.SubElement(allowed, ns + 'address').text = workstation_ip
    with tempfile.NamedTemporaryFile(dir=Path(target).parent, delete=False) as stream:
        document.write(stream, encoding='utf-8', xml_declaration=True)
    Path(stream.name).replace(target)


if __name__ == '__main__':
    write_profile(*sys.argv[1:])
