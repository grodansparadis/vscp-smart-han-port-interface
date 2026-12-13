#!/usr/bin/env python3
"""Draw the P1 meter simulator schematics as SVG (docs style).

Usage: python3 schematics.py ../../docs/images
"""
import sys

INK = '#1f2d3a'
SUB = '#5b6b7a'
BLUE = '#2f6fb0'
GREEN = '#2e9e6b'
GREY = '#8a99a8'
BOXF = '#f1f4f7'


class Svg:
    def __init__(self, w, h, title):
        self.w, self.h = w, h
        self.o = [f"<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 {w} {h}' width='{w}' height='{h}' "
                  f"font-family='Helvetica, Arial, sans-serif'>", f"<title>{title}</title>",
                  f"<rect x='1' y='1' width='{w-2}' height='{h-2}' rx='10' fill='#ffffff' stroke='#d0d7de'/>"]

    def add(self, s):
        self.o.append(s)

    def text(self, x, y, s, size=13, color=INK, anchor='start', bold=False, italic=False):
        s = s.replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;')
        self.add(f"<text x='{x}' y='{y}' font-size='{size}' fill='{color}' text-anchor='{anchor}'"
                 f"{' font-weight=\"bold\"' if bold else ''}{' font-style=\"italic\"' if italic else ''}>{s}</text>")

    def wire(self, *pts, color=INK, w=1.8, dash=None):
        p = ' '.join(f'{x},{y}' for x, y in pts)
        d = f" stroke-dasharray='{dash}'" if dash else ''
        self.add(f"<polyline points='{p}' fill='none' stroke='{color}' stroke-width='{w}' "
                 f"stroke-linejoin='round' stroke-linecap='round'{d}/>")

    def dot(self, x, y, color=INK):
        self.add(f"<circle cx='{x}' cy='{y}' r='3.6' fill='{color}'/>")

    def res_h(self, x1, x2, y, ref, val, extra=None):
        """Horizontal resistor between x1 and x2 (box in the middle)."""
        m = (x1 + x2) / 2
        self.wire((x1, y), (m - 22, y))
        self.wire((m + 22, y), (x2, y))
        self.add(f"<rect x='{m-22}' y='{y-8}' width='44' height='16' fill='#fff' stroke='{INK}' stroke-width='1.8'/>")
        if extra == 'ptc':
            self.wire((m - 28, y + 13), (m + 20, y - 13), (m + 28, y - 13), w=1.4)
        self.text(m, y - 15, ref, 12, SUB, 'middle')
        self.text(m, y + 26, val, 12.5, INK, 'middle', bold=True)

    def res_v(self, x, y1, y2, ref, val, side='right'):
        m = (y1 + y2) / 2
        self.wire((x, y1), (x, m - 20))
        self.wire((x, m + 20), (x, y2))
        self.add(f"<rect x='{x-8}' y='{m-20}' width='16' height='40' fill='#fff' stroke='{INK}' stroke-width='1.8'/>")
        if side == 'right':
            self.text(x + 14, m - 3, ref, 12, SUB)
            self.text(x + 14, m + 13, val, 12.5, INK, bold=True)
        else:
            self.text(x - 14, m - 3, ref, 12, SUB, 'end')
            self.text(x - 14, m + 13, val, 12.5, INK, 'end', bold=True)

    def gnd(self, x, y):
        self.wire((x, y), (x, y + 10))
        self.wire((x - 12, y + 10), (x + 12, y + 10))
        self.wire((x - 7, y + 15), (x + 7, y + 15))
        self.wire((x - 3, y + 20), (x + 3, y + 20))

    def npn(self, cx, cy, ref, val, mirror=False):
        """NPN transistor. Returns (base, collector, emitter) connection points."""
        s = -1 if mirror else 1
        self.add(f"<circle cx='{cx}' cy='{cy}' r='24' fill='#fff' stroke='{INK}' stroke-width='1.8'/>")
        bx = cx - s * 9
        self.wire((bx, cy - 13), (bx, cy + 13), w=3)
        base = (cx - s * 34, cy)
        self.wire(base, (bx, cy))
        col = (cx + s * 10, cy - 34)
        emi = (cx + s * 10, cy + 34)
        self.wire((bx, cy - 6), (cx + s * 10, cy - 17), col)
        self.wire((bx, cy + 6), (cx + s * 10, cy + 17), emi)
        # Emitter arrow
        ax, ay = cx + s * 10, cy + 17
        self.add(f"<path d='M{ax},{ay} L{ax - s*9},{ay - 1} L{ax - s*4},{ay - 8} z' fill='{INK}'/>")
        tx = cx + s * 22
        self.text(tx, cy + 36, ref, 12, SUB, 'start' if s > 0 else 'end')
        self.text(tx, cy + 52, val, 12.5, INK, 'start' if s > 0 else 'end', bold=True)
        return base, col, emi

    def block(self, x, y, w, h, title, sub, pins, side):
        """Box with pins on one side. pins: list of (y, label). Returns {label: (x, y)}."""
        self.add(f"<rect x='{x}' y='{y}' width='{w}' height='{h}' rx='8' fill='{BOXF}' stroke='{GREY}' stroke-width='1.6'/>")
        self.text(x + w / 2, y + 22, title, 14.5, INK, 'middle', bold=True)
        for i, line in enumerate(sub):  # Description at the bottom, clear of the pins
            self.text(x + w / 2, y + h - 14 - 16 * (len(sub) - 1 - i), line, 12, SUB, 'middle')
        out = {}
        for py, label in pins:
            if side == 'right':
                px = x + w
                self.wire((px - 6, py), (px, py))
                self.text(px - 10, py + 4.5, label, 12.5, INK, 'end', bold=True)
            else:
                px = x
                self.wire((px, py), (px + 6, py))
                self.text(px + 10, py + 4.5, label, 12.5, INK, 'start', bold=True)
            out[label] = (px, py)
        return out

    def group(self, x, y, w, h, label):
        self.add(f"<rect x='{x}' y='{y}' width='{w}' height='{h}' rx='10' fill='none' stroke='{GREY}' "
                 f"stroke-dasharray='7 5' stroke-width='1.3'/>")
        self.text(x + w - 10, y + 18, label, 12, SUB, 'end', italic=True)

    def save(self, path):
        self.o.append('</svg>')
        open(path, 'w').write('\n'.join(self.o) + '\n')


def rj12(svg, x, top, extra_note):
    pins = [(110, '1  +5 V'), (250, '2  REQ'), (330, '5  DATA'), (370, '4  n.c.'), (410, '3  GND'), (450, '6  GND')]
    p = svg.block(x, top, 170, 440, 'RJ12 (6P6C)', ['to the P1 reader', extra_note], pins, 'left')
    # 4 not connected, 3 and 6 to ground
    px, py = p['4  n.c.']
    svg.wire((px - 14, py - 6), (px - 2, py + 6), w=1.6)
    svg.wire((px - 14, py + 6), (px - 2, py - 6), w=1.6)
    for k in ('3  GND', '6  GND'):
        px, py = p[k]
        svg.wire((px, py), (px - 30, py))
        svg.gnd(px - 30, py)
    return p


def data_stage(svg, src, rj):
    """src: (x, y) of TXD / GPIO. 1k to base, 10k base-emitter, collector to pin 5."""
    sx, sy = src
    svg.res_h(sx, sx + 140, sy, 'R1', '1 kΩ')
    n1 = (sx + 175, sy)
    svg.wire((sx + 140, sy), n1)
    svg.dot(*n1)
    base, col, emi = svg.npn(sx + 255, sy, 'Q1', 'BC847')
    svg.wire(n1, base)
    svg.res_v(n1[0], sy, sy + 75, 'R2', '10 kΩ', side='left')
    svg.gnd(n1[0], sy + 75)
    svg.wire(emi, (emi[0], sy + 50))
    svg.gnd(emi[0], sy + 50)
    p5 = rj['5  DATA']
    svg.wire(col, (col[0], p5[1]), p5)
    svg.text(col[0] + 40, p5[1] + 18, 'open collector, the reader pulls up', 11.5, SUB, italic=True)


def supply(svg, src, rj):
    p1 = rj['1  +5 V']
    svg.wire(src, (src[0] + 200, src[1]))
    svg.res_h(src[0] + 200, src[0] + 320, src[1], 'F1', 'PTC 250 mA', extra='ptc')
    svg.wire((src[0] + 320, src[1]), p1)


def usb_ttl(path):
    svg = Svg(960, 600, 'P1 meter simulator with a USB to TTL serial adapter')
    svg.text(30, 36, 'P1 meter simulator: USB to TTL serial adapter (simulator/pc)', 17, INK, bold=True)
    pins = [(110, '5V'), (155, 'VCCIO'), (210, 'CTS'), (370, 'TXD'), (420, 'GND')]
    a = svg.block(30, 60, 170, 470, 'USB to TTL', ['serial adapter', 'FT232R, CH340, CP2102', '3.3 V or 5 V logic'], pins, 'right')
    rj = rj12(svg, 760, 60, 'like a meter')
    supply(svg, a['5V'], rj)
    data_stage(svg, a['TXD'], rj)
    gx, gy = a['GND']
    svg.wire((gx, gy), (gx + 40, gy))
    svg.gnd(gx + 40, gy)

    # Optional data request -> CTS
    svg.group(240, 135, 490, 175, 'Optional: data request on CTS (p1sim-pc -c)')
    cx, cy = a['CTS']
    vx, vy = a['VCCIO']
    n3 = (300, cy)
    svg.wire((vx, vy), (300, vy))
    svg.res_v(300, vy, cy, 'R5', '10 kΩ')
    svg.dot(*n3)
    base, col, emi = svg.npn(440, 250, 'Q2', 'BC847', mirror=True)
    svg.wire((cx, cy), n3, (col[0], cy), col)
    svg.gnd(emi[0], emi[1])
    p2 = rj['2  REQ']
    n4 = (560, p2[1])
    svg.res_h(n4[0], p2[0] - 20, p2[1], 'R3', '10 kΩ')
    svg.wire((p2[0] - 20, p2[1]), p2)
    svg.wire(base, n4)
    svg.dot(*n4)
    # R4 base to ground, drawn downwards from n4
    svg.res_v(n4[0], p2[1], p2[1] + 50, 'R4', '10 kΩ')
    svg.gnd(n4[0], p2[1] + 50)

    svg.text(30, 570, 'REQ high: Q2 pulls CTS low = CTS active. TXD idle high: Q1 on, line low = P1 idle (inverted, like a meter).',
             12, SUB, italic=True)
    svg.save(path)


def esp32(path):
    svg = Svg(960, 600, 'P1 meter simulator with an ESP32-C3')
    svg.text(30, 36, 'P1 meter simulator: ESP32-C3 board (simulator/)', 17, INK, bold=True)
    pins = [(110, '5V'), (250, 'GPIO6'), (370, 'GPIO7'), (420, 'GND')]
    a = svg.block(30, 60, 170, 470, 'ESP32-C3', ['DevKitM-1, SuperMini, …', 'USB: power, log, flash', 'GPIO7 = UART1 TX'], pins, 'right')
    rj = rj12(svg, 760, 60, 'like a meter')
    supply(svg, a['5V'], rj)
    data_stage(svg, a['GPIO7'], rj)
    gx, gy = a['GND']
    svg.wire((gx, gy), (gx + 40, gy))
    svg.gnd(gx + 40, gy)

    svg.group(240, 165, 490, 145, 'Optional: data request on GPIO6 (menuconfig: Data request input GPIO = 6)')
    p2 = rj['2  REQ']
    gp = a['GPIO6']
    n = (420, p2[1])
    svg.wire(gp, n)
    svg.dot(*n)
    svg.res_h(n[0], p2[0] - 20, p2[1], 'R3', '10 kΩ')
    svg.wire((p2[0] - 20, p2[1]), p2)
    svg.res_v(n[0], p2[1], p2[1] + 50, 'R4', '20 kΩ')
    svg.gnd(n[0], p2[1] + 50)
    svg.text(600, 290, 'divider: 5 V → 3.3 V', 12, SUB, italic=True)

    svg.text(30, 570, 'GPIO7 idle high: Q1 on, line low = P1 idle (inverted, like a meter). The ESP32-C3 is not 5 V tolerant: never connect a GPIO to the 5 V pull-up.',
             12, SUB, italic=True)
    svg.save(path)


if __name__ == '__main__':
    out = sys.argv[1]
    usb_ttl(out + '/simulator-usb-ttl.svg')
    esp32(out + '/simulator-esp32c3.svg')
