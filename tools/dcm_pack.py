#!/usr/bin/env python3
"""Makes a .dcm: dcm_pack.py input output.dcm [--video-only] [--size WxH] [--rate BITS] [--seconds N]

MPEG-1 video goes in as it is (no re-encode). Anything else, or --size/--start/--seconds, is
encoded: ffmpeg reads it and scales it to --size (640x360 by default, letterboxed), and
dcm-encode (run make first) makes MPEG-1 of it that the Dreamcast decodes quickly, at --rate (2M).
Its frame rate is kept up to 30, halved above that. It reads the movie twice, the first time to see what each scene
takes (--quick: only once). Any sound becomes the Dreamcast's sound
chip's own ADPCM, 44.1 kHz (353 kbit/s in stereo).
"""
import argparse
from fractions import Fraction
import json
from pathlib import Path
import re
import struct
import subprocess
import tempfile

NO_TIMESTAMP = -(1 << 63)


# MPEG-1's, up to 30
RATES = [Fraction(24000, 1001), Fraction(24), Fraction(25), Fraction(30000, 1001), Fraction(30)]


def probe(path, packets=False):
    command = ['ffprobe', '-v', 'error', '-show_streams', '-show_format', '-of', 'json', str(path)]
    if packets:
        command[3:3] = ['-show_packets', '-show_data']
    return json.loads(subprocess.run(command, check=True, capture_output=True, text=True).stdout)


TOOLS = Path(__file__).resolve().parent.parent / 'build'
SAMPLE_RATE = 44100
CHUNK = 4096           # samples of a channel in a packet, as dcm_adpcm.c has it
AUDIO_AHEAD = 45000    # as dreampeg.h has it


def tool(name):
    if not (TOOLS / name).exists():
        raise SystemExit(f"{TOOLS / name} isn't there: run make first")
    return str(TOOLS / name)


def trim(start, seconds):
    return (['-ss', str(start)] if start else []) + (['-t', str(seconds)] if seconds else [])


def encode(source, target, stream, args):
    """The video to target, as an MPEG-1 elementary stream; its frame rate"""
    w, h = (args.size or '640x360').split('x')
    fps = frame_rate(stream)
    while fps > 30:
        fps /= 2
    if fps not in RATES:
        fps = min((r for r in RATES), key=lambda r: abs(r - fps))
    reader = ['ffmpeg', '-v', 'warning', '-nostdin'] + trim(args.start, args.seconds) + [
        '-i', str(source), '-map', '0:v:0', '-an',
        '-vf', f'scale={w}:{h}:force_original_aspect_ratio=decrease:force_divisible_by=2,'
        f'pad={w}:{h}:(ow-iw)/2:(oh-ih)/2,setsar=1,'
        # The PVR's YUV to RGB is BT.601's, black 0 and white 255, not video's 16 and 235
        'scale=out_color_matrix=bt601:out_range=pc,format=yuv420p,setparams=range=tv',
        '-r', str(fps), '-pix_fmt', 'yuv420p', '-f', 'yuv4mpegpipe', '-']
    writer = [tool('dcm-encode'), str(target), '--rate', str(bits(args.rate)), '--cost', str(args.cost)]
    stats = str(target) + '.stats'
    for options in [[]] if args.quick else [['--stats', stats], ['--plan', stats]]:
        with subprocess.Popen(reader, stdout=subprocess.PIPE) as r:
            encoded = subprocess.run(writer + options, stdin=r.stdout).returncode
            r.stdout.close()
        if encoded or r.returncode:
            raise SystemExit('the conversion failed')
    return fps


def sound(source, stream, directory, pts, late, seconds, cut):
    """The sound as ADPCM packets, and its channels. pts: the first picture's; late: how far into
    the file that is, in seconds; seconds: the video's length (the sound goes on a little after)"""
    channels = min(int(stream['channels']), 2)
    # Gaps filled, and from the file's start even if the sound starts later
    filters = f'aresample={SAMPLE_RATE}:async=1:first_pts=0,atrim=start={late:.6f},asetpts=PTS-STARTPTS,apad'
    reader = ['ffmpeg', '-v', 'warning', '-nostdin'] + cut + [
        '-i', str(source), '-map', '0:a:0', '-af', filters, '-ac', str(channels), '-ar', str(SAMPLE_RATE),
        '-t', f'{seconds + 1:.6f}', '-f', 's16le', '-']
    target = Path(directory) / 'movie.adpcm'
    with subprocess.Popen(reader, stdout=subprocess.PIPE) as r:
        encoded = subprocess.run([tool('dcm-adpcm'), str(channels), str(target)], stdin=r.stdout).returncode
        r.stdout.close()
    if encoded or r.returncode:
        raise SystemExit("the sound's conversion failed")
    data, size = target.read_bytes(), CHUNK // 2 * channels
    times = (pts + round(i * CHUNK * 90000 / SAMPLE_RATE) for i in range(len(data) // size))
    return [(2, t, t, True, data[i * size:(i + 1) * size]) for i, t in enumerate(times)], channels


def bits(rate):
    scale = {'k': 1000, 'm': 1000000}.get(rate[-1].lower())
    return round(float(rate[:-1]) * scale) if scale else int(rate)


def frame_rate(stream):
    for key in ('avg_frame_rate', 'r_frame_rate'):
        n, _, d = stream.get(key, '0/0').partition('/')
        if int(n) and int(d):
            return Fraction(int(n), int(d))
    return Fraction(30000, 1001)


def payload(packet):
    # ffprobe's hex dump: "offset: 8 groups of 4 hex digits  ascii" a line
    return b''.join(bytes.fromhex(line.split(': ', 1)[1][:39])
                    for line in packet['data'].splitlines() if line)


def ticks(packet, key, stream):  # 90 kHz
    if key not in packet:
        return NO_TIMESTAMP
    return round(int(packet[key]) * Fraction(stream['time_base']) * 90000)


def pictures(path, fps):
    """An elementary stream's pictures, as packets: (kind, dts, pts, key, data)"""
    data = path.read_bytes()
    starts, first = [], None  # a picture's packet starts at the headers before it
    for m in re.finditer(rb'\x00\x00\x01[\x00\xb3\xb8]', data):
        first = m.start() if first is None else first
        if data[m.start() + 3] == 0:
            starts.append((first, m.start()))
            first = None
    group = shown = 0
    packets = []
    for i, (start, picture) in enumerate(starts):
        if picture != start:  # a new group: numbers in display order start again
            group = shown
        header = int.from_bytes(data[picture + 4:picture + 8], 'big')
        number, kind = group + (header >> 22), header >> 19 & 7
        shown = max(shown, number + 1)
        end = starts[i + 1][0] if i + 1 < len(starts) else len(data)
        packets.append((1, round(i / fps * 90000), round((number + 1) / fps * 90000), kind == 1, data[start:end]))
    return packets


def progressive(stream, args):
    return not args.interlaced and stream.get('field_order') not in ('tt', 'bb', 'tb', 'bt')


def write(target, size, fps, channels, video, audio, one_moment):
    # In decoding order, the sound ahead so the player always has some to give the chip
    packets = sorted(video + audio, key=lambda p: p[1] - (AUDIO_AHEAD if p[0] == 2 else 0))
    with open(target, 'wb') as out:
        out.write(struct.pack('<8s10I80x', b'DREAMPEG', 1, 128, *size, fps.numerator, fps.denominator,
                              2 if audio else 0, SAMPLE_RATE if audio else 0, channels, int(one_moment)))
        for kind, dts, pts, key, data in packets:
            out.write(struct.pack('<IIqqII', kind, len(data), pts, dts, int(key), 0))
            out.write(data + bytes(-len(data) % 32))
        out.write(bytes(32))
    print(f'{target}: {len(video)} video packets, {len(audio)} audio')


def pack(source, target, video_only, one_moment):
    """MPEG-1 as it is"""
    info = probe(source, packets=True)
    stream = next(s for s in info['streams'] if s['codec_type'] == 'video')
    track = next((s for s in info['streams'] if s['codec_type'] == 'audio'), None)
    fps, packets, last = frame_rate(stream), [], None
    for p in info['packets']:
        if p['stream_index'] != stream['index']:
            continue
        dts, pts = ticks(p, 'dts', stream), ticks(p, 'pts', stream)
        # Some have none: a picture on from the last
        if dts == NO_TIMESTAMP:
            dts = pts if last is None and pts != NO_TIMESTAMP else (last or 0) + round(90000 / fps) * (last is not None)
        last = dts
        packets.append((1, dts, pts, 'K' in p.get('flags', ''), payload(p)))
    audio, channels = [], 0
    if track and not video_only:
        first = min((p[2] for p in packets if p[2] != NO_TIMESTAMP), default=packets[0][1])
        # ffmpeg's times are from the file's start
        late = max(first / 90000 - float(info['format'].get('start_time', 0)), 0)
        with tempfile.TemporaryDirectory() as directory:
            audio, channels = sound(source, track, directory, first, late, float(len(packets) / fps), [])
    write(target, (int(stream['width']), int(stream['height'])), fps, channels, packets, audio,
          one_moment)


def convert(source, target, streams, args):
    video = next(s for s in streams if s['codec_type'] == 'video')
    track = next((s for s in streams if s['codec_type'] == 'audio'), None)
    with tempfile.TemporaryDirectory() as directory:
        stream = Path(directory) / 'movie.m1v'
        fps = encode(source, stream, video, args)
        packets, audio, channels = pictures(stream, fps), [], 0
        if track and not args.video_only:
            audio, channels = sound(source, track, directory, round(90000 / fps), 0, float(len(packets) / fps),
                                    trim(args.start, args.seconds))
        size = tuple(int(n) for n in (args.size or '640x360').split('x'))
        write(target, size, fps, channels, packets, audio, progressive(video, args))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('input', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--video-only', action='store_true')
    parser.add_argument('--size', help='encode at WxH (default 640x360)')
    parser.add_argument('--rate', default='2M', help='bits a second when encoding (default 2M)')
    parser.add_argument('--cost', type=float, default=0.4,
                        help='how much quick decoding counts against quality (default 0.4, 0 not at all)')
    parser.add_argument('--quick', action='store_true', help='encode in one pass: half the time, worse busy scenes')
    parser.add_argument('--interlaced', action='store_true',
                        help="for an interlaced movie whose file doesn't say so (MPEG-1 can't): hides its combing")
    parser.add_argument('--start', type=float, help='encode from this many seconds in')
    parser.add_argument('--seconds', type=float, help='encode only this many seconds')
    args = parser.parse_args()
    streams = probe(args.input)['streams']
    video = next(s for s in streams if s['codec_type'] == 'video')
    if video['codec_name'] == 'mpeg1video' and not (args.size or args.start or args.seconds):
        pack(args.input, args.output, args.video_only, progressive(video, args))
    else:
        convert(args.input, args.output, streams, args)


if __name__ == '__main__':
    main()
