"""Glue: simulated bytes -> PacketParser -> ScanAssembler -> scans (with odometry at the cut)."""
from roomba.lidar import ld06
from roomba.slam import simulator as sim


def bytes_to_scans(res):
    """Run the real LD06 decoder over the simulated byte stream.

    Returns a list of dicts: scan (ld06.Scan), odom (pose at scan end), true (true pose at scan end),
    t (time at scan end), packet index. Also returns parser stats.
    """
    parser, asm = ld06.PacketParser(), ld06.ScanAssembler()
    out = []
    for n, raw in enumerate(res.stream):
        for pkt in parser.feed(raw):
            scan = asm.add(pkt)
            if scan is not None:
                out.append({'scan': scan, 'odom': tuple(res.odom_pose[n]),
                            'true': tuple(res.true_pose[n]), 't': float(res.pkt_time[n]), 'pkt': n})
    stats = {'packets_sent': len(res.stream), 'packets_ok': parser.good, 'packets_bad_crc': parser.bad,
             'packets_corrupted_injected': res.n_corrupted, 'scans': len(out)}
    return out, stats
