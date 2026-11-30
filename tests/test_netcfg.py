"""Laptop-side network helpers: Fast DDS profile, route status, NetworkManager route commands (no network access)."""
import xml.etree.ElementTree as ET

import pytest

from x2_teleop import netcfg
from x2_teleop.config import load_config, network_config, vision_config
from x2_teleop.netcfg import NetworkConfig, fastdds_profile_xml, nm_route_commands, parse_nm_routes, route_status

NET = NetworkConfig()


def test_config_sections_load():
    cfg = load_config()
    net = network_config(cfg)
    assert net.soc1_ip in net.dds_peers and net.wired_subnet == "10.0.1.0/24" and net.max_initial_peers_range >= 20
    vis = vision_config(cfg)
    assert len(vis.topics) >= 1 and all(t.endswith("/compressed") for _, t in vis.topics)
    assert vis.topic_for(None) == vis.topics[0][1] and vis.topic_for("/nope") == vis.topics[0][1]
    assert vis.topic_for(vis.topics[-1][1]) == vis.topics[-1][1]


def test_network_config_validation():
    with pytest.raises(ValueError):
        NetworkConfig(soc1_ip="192.168.77.5")                     # not inside the wired subnet
    with pytest.raises(ValueError):
        NetworkConfig(max_initial_peers_range=1)
    with pytest.raises(ValueError):
        NetworkConfig(default_wifi_ip="robot")
    assert netcfg.valid_ipv4("192.168.77.37") and not netcfg.valid_ipv4("192.168.0") and not netcfg.valid_ipv4("::1")


def test_fastdds_profile_names_every_peer():
    xml = fastdds_profile_xml(NET)
    root = ET.fromstring(xml)
    ns = {"p": "http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"}
    addrs = [e.text for e in root.findall(".//p:initialPeersList/p:locator/p:udpv4/p:address", ns)]
    assert addrs == list(NET.dds_peers)
    assert root.find(".//p:transport_descriptor/p:maxInitialPeersRange", ns).text == str(NET.max_initial_peers_range)
    assert root.find(".//p:participant/p:rtps/p:useBuiltinTransports", ns).text == "false"
    assert root.find(".//p:participant", ns).get("is_default_profile") == "true"


def test_write_profile_is_idempotent(tmp_path):
    p = netcfg.write_fastdds_profile(NET, tmp_path / "a" / "prof.xml")
    m1 = p.stat().st_mtime_ns
    assert netcfg.write_fastdds_profile(NET, p) == p and p.stat().st_mtime_ns == m1     # unchanged content → not rewritten
    assert "10.0.1.40" in p.read_text()


def test_route_status_cases():
    direct = {"dst": "10.0.1.41", "dev": "enp1s0", "prefsrc": "10.0.1.2"}
    via_robot = {"dst": "10.0.1.41", "gateway": "192.168.77.37", "dev": "wlp2s0", "prefsrc": "192.168.77.2"}
    via_router = {"dst": "10.0.1.41", "gateway": "192.168.77.1", "dev": "wlp2s0", "prefsrc": "192.168.77.2"}
    assert route_status(NET, None, direct).ok and route_status(NET, "192.168.77.37", direct).ok        # cable always fine
    assert route_status(NET, "192.168.77.37", via_robot).ok and route_status(NET, "192.168.77.37", via_robot).gateway == "192.168.77.37"
    bad = route_status(NET, "192.168.77.37", via_router)
    assert not bad.ok and "192.168.77.1" in bad.detail and "192.168.77.37" in bad.detail
    assert not route_status(NET, None, via_router).ok                                                # wired target through a router: no
    assert not route_status(NET, "192.168.77.37", {}).ok                                             # no route at all


def test_nm_route_parsing_both_formats():
    assert parse_nm_routes("10.0.1.0/24 192.168.77.37") == [("10.0.1.0/24", "192.168.77.37")]
    assert parse_nm_routes("10.0.1.0/24 192.168.77.37, 10.9.0.0/16 192.168.77.5 100") == [("10.0.1.0/24", "192.168.77.37"),
                                                                                         ("10.9.0.0/16", "192.168.77.5")]
    assert parse_nm_routes("{ ip = 10.0.1.0/24, nh = 192.168.77.37 }") == [("10.0.1.0/24", "192.168.77.37")]
    assert parse_nm_routes("") == [] and parse_nm_routes(None) == []


def test_nm_route_commands_replace_stale_entry():
    cmds = nm_route_commands("SiteWifi", "wlp2s0", NET, "192.168.77.50", [("10.0.1.0/24", "192.168.77.37"), ("10.9.0.0/16", "192.168.77.5")])
    assert cmds == [["nmcli", "connection", "modify", "SiteWifi", "-ipv4.routes", "10.0.1.0/24 192.168.77.37"],
                    ["nmcli", "connection", "modify", "SiteWifi", "+ipv4.routes", "10.0.1.0/24 192.168.77.50"],
                    ["nmcli", "device", "reapply", "wlp2s0"]]
    assert nm_route_commands("c", "d", NET, "192.168.77.37", [("10.0.1.0/24", "192.168.77.37")]) == [["nmcli", "device", "reapply", "d"]]
    assert netcfg.add_wifi_route(NET, "not-an-ip")[0] is False
