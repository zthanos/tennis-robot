#!/usr/bin/env python3
"""Add the P2-108d component key and HOLD watermark to review PNGs."""
from pathlib import Path
import sys
from PIL import Image, ImageDraw, ImageFont

out=Path(sys.argv[1])
try:
    font=ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",25)
    small=ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",21)
except OSError:
    font=ImageFont.load_default(size=25);small=ImageFont.load_default(size=21)
keys=["1 cassette / cheeks / pivot", "2 P2-40 split decks",
      "3 real A1 wheels (static)", "4 D5065 dummies",
      "5 flange + spider + short D-clamp", "6 gas-strut land Y+170",
      "7 FIT0186 / 20T pulleys / GT2-160", "8 KFL08 / thrust stack / Tr8 / G14 nut"]
for path in sorted(out.glob("p2108d_*.png")):
    im=Image.open(path).convert("RGBA")
    d=ImageDraw.Draw(im,"RGBA")
    x0=1040
    d.rectangle((x0,20,1780,305),fill=(255,255,255,218),outline=(20,20,20,255),width=2)
    d.text((x0+20,32),"P2-108d — HOLD / ΜΗΝ ΤΥΠΩΣΕΤΕ",font=font,fill=(170,0,0,255))
    for i,line in enumerate(keys): d.text((x0+22,75+i*27),line,font=small,fill=(10,10,10,255))
    if "exploded" in path.name:
        d.rectangle((1010,330,1780,510),fill=(255,255,255,218),outline=(20,20,20,255),width=2)
        d.text((1030,342),"Σειρά: cassette → actuator carrier/KFL08 → Tr8/nut",font=small,fill=(10,10,10,255))
        d.text((1030,376),"→ cheeks/decks → wheel −Y → wheel +Y",font=small,fill=(10,10,10,255))
        d.text((1030,410),"Ανά τροχό: A1 → flange → spider → short D-clamp",font=small,fill=(10,10,10,255))
        d.text((1030,444),"→ D5065 dummy → PCD30 deck (χωρίς περιστροφή)",font=small,fill=(10,10,10,255))
    im.convert("RGB").save(path,optimize=True)
