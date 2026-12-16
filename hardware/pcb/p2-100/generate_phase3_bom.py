#!/usr/bin/env python3
"""Generate Phase 3b JLC, THT, harness and cost snapshots (2026-12-13)."""

from __future__ import annotations
import csv
from pathlib import Path

ROOT = Path(__file__).resolve().parent
VAT, USD_EUR = 0.24, 0.86

# comment, designators, footprint, LCSC, MPN, class, public stock, unit USD
PARTS = [
 ("220uF 25V","C2","CP_Elec_6.3x7.7","C4747974","RST220UF25V019","Extended",87810,.0338),
 ("100nF 50V X7R","C3,C4,C5,C6,C7,C8,C9,C10,C11,C12","C_0805_2012Metric","C49678","CC0805KRX7R9BB104","Basic",9415140,.0206),
 ("Green LED","D10","LED_0805_2012Metric","C2297","KT-0805G","Basic",2763300,.0166),
 ("PTC 0.25A hold 30V","F1","Fuse_1206_3216Metric","C70070","nSMD025-30V","Extended",107320,.0750),
 ("PTC 0.20A hold 30V","F2,F3","Fuse_1206_3216Metric","C220145","FSMD020-1206-R","Extended",19030,.0692),
 ("470R 1%","R1","R_0805_2012Metric","C17710","0805W8F4700T5E","Basic/public stock",2500000,.0052),
 ("68R 1%","R101,R102,R103,R104,R105,R106,R107,R108","R_0805_2012Metric","C17802","0805W8F680JT5E","Extended",126200,.0032),
 ("220R 1%","R109,R110","R_0805_2012Metric","C17557","0805W8F2200T5E","Basic/public stock",524800,.0055),
 ("0R","R111,R112","R_0805_2012Metric","C17477","0805W8F0000T5E","Basic/public stock",5400000,.0045),
 ("2.2k 1%","R130","R_0805_2012Metric","C17520","0805W8F2201T5E","Basic/public stock",3100000,.0055),
]
DNP = [
 ("1nF DNP","C101,C102,C103,C104,C105,C106,C107,C108,C109,C110","C_0805_2012Metric","","DNP Rev1"),
 ("Quad ESD array","D101,D102,D103,D104,D105,D106,D107,D108,D109,D110,D111,D112","SOT-353_SC-70-5","C5116450 / C5182057","DNP Rev1: no verified JLC feeder"),
 ("PTC 0.10A DNP","F4","Fuse_1206_3216Metric","C220143","DNP Rev1"),
 ("I2C pull-up DNP","R120,R121","R_0805_2012Metric","","DNP Rev1"),
 ("BTS3 limit links DNP","R122,R123","R_0805_2012Metric","C17477","DNP Rev1"),
]

# ref, destination, PA circuits, used, cut mm, opposite end, instruction, status
HARNESSES = [
 ("J2","control panel: START / NC E-stop / LED",8,6,350,"insulated 2.8 mm FASTON females (measure actual tabs first)","1/2 START/GND; 3/4 NC E-stop/GND; 5/6 LED+/GND; 7/8 blank; clip to panel post","BUILD"),
 ("J5","LF FIT0403 encoder",4,4,1100,"genuine FIT0403 6-way JST-XH interface, positions 3..6","PA1->XH5 A; PA2->XH6 B; PA3->XH4 5V; PA4->XH3 GND; XH1/2 motor only","BUILD"),
 ("J6","LR FIT0403 encoder",5,4,600,"genuine FIT0403 6-way JST-XH interface, positions 3..6","PA1->XH5 A; PA2->XH6 B; PA3->XH4 5V; PA4->XH3 GND; PA5 blank","BUILD"),
 ("J7","RF FIT0403 encoder",6,4,1100,"genuine FIT0403 6-way JST-XH interface, positions 3..6","PA1->XH5 A; PA2->XH6 B; PA3->XH4 5V; PA4->XH3 GND; PA5/6 blank","BUILD"),
 ("J8","RR FIT0403 encoder",7,4,600,"genuine FIT0403 6-way JST-XH interface, positions 3..6","bench swap: PA1->XH6 B; PA2->XH5 A; PA3->XH4 5V; PA4->XH3 GND; rest blank","BUILD"),
 ("J11","GY-521 / MPU6050 on P2-77 rail mount",9,4,800,"Molex KK-254 1x8 22-01-3087 + 08-50-0032 contacts","PA1 5V; PA2 GND; PA3 SCL; PA4 SDA; 5..9 blank; verify module labels","BUILD"),
 ("J12","AS5600 hinge module",10,5,900,"Molex KK-254 1x7 22-01-3077 + 08-50-0032 contacts","PA1 DIR->GND; PA2 blank; PA3 VCC; PA4 GND; PA5 SCL; PA6 SDA; rest blank","BUILD"),
 ("J13","entry + exit IR break beams",11,10,1100,"JST-XH 2-way emitter + 3-way receiver housings at each sensor bracket","1/2 entry emitter; 3/4/5 entry receiver 5V/GND/signal; 7/8 exit emitter; 9/10/6 exit receiver 5V/GND/signal; 11 blank","BUILD"),
 ("J21","BTS7960 #1 drive-left in power box",12,6,300,"Molex KK-254 1x8 22-01-3087 + 08-50-0032 contacts","PA1 RPWM; 2 LPWM; 3 R_EN; 4 L_EN; 5 VCC; 6 GND; BTS R_IS/L_IS blank; printed clip/tie","BUILD"),
 ("J22","BTS7960 #2 drive-right in power box",13,6,300,"Molex KK-254 1x8 22-01-3087 + 08-50-0032 contacts","PA1 RPWM; 2 LPWM; 3 R_EN; 4 L_EN; 5 VCC; 6 GND; remaining PA/BTS IS blank","BUILD"),
 ("J23","BTS7960 #3 tilt in power box",14,6,300,"Molex KK-254 1x8 22-01-3087 + 08-50-0032 contacts","PA1 RPWM; 2 LPWM; 3 R_EN after limit; 4 L_EN after limit; 5 VCC; 6 GND; IS blank","BUILD"),
 ("J24","BTS7960 #4 reserve",16,0,0,"none","header and harness DNP Rev1","DNP"),
 ("J30","future flywheel controller",15,8,900,"device connector TBD after controller selection","prepare PA pigtail only; do not terminate opposite end","HOLD"),
 ("J31","regulated external 5V source",3,2,300,"bootlace ferrules E0508 into converter screw terminals","PA1 regulated +5V; PA2 GND; PA3 blank; 22 AWG red/black; strain relief","BUILD"),
 ("J40","tilt limit/IS/encoder reserve",10,0,0,"none","header and harness DNP Rev1","DNP"),
]

# populate, item, mpn, qty, spare, supplier, unit EUR ex VAT, note
THT = [
 ("YES","JST PA side-entry PCB headers S03..S15","SxxB-PASK-2",13,13,"JST/GAM-GEC mixed lot",.60,"one pin-count per active destination; official drawing audited"),
 ("YES","JST PA cable housings PAP-03..PAP-15","PAP-xxV-S",13,13,"DigiKey/JST mixed lot",.25,"one active housing plus one assembly spare each"),
 ("YES","JST PA pre-crimp lead 203.2 mm","APAPA22K203",50,5,"DigiKey 455-3356-ND",.2672,"cut in half gives 100 terminated PCB pigtails"),
 ("YES","vertical shrouded IDC header 2x25","61205021621",2,1,"Buerklin 57F1105 / RS 823-6456",1.54,"one per PCB; no ejectors; tray clip/tie retention"),
 ("YES","IDC socket 2x25 with strain relief","61205023021",2,1,"DigiKey 732-5449-ND",1.51,"one per ribbon end plus one spare"),
 ("YES","50-way 28AWG ribbon, per foot","3365/50 300SF",1,0,"DigiKey MC50G-300-ND",3.17,"cut after physical routing; red conductor to pin 1"),
 ("YES","Mega long-tail shield header set","Samtec ESQ family / Mega set",1,1,"supplier quote",12.00,"D0..D53, POWER, A0..A15; verify 12 mm stack and USB-B clearance"),
 ("YES","source-select jumper/header","2.54mm 1x3 + shunt",1,1,"DigiKey generic",.80,"THT user solder"),
]
HARNESS_MATERIALS = [
 ("22AWG stranded hook-up wire, mixed colours","UL1007 22AWG","50 m",20.00,"extensions after PA pigtails"),
 ("JST XH encoder transition parts","XHP-6 + B6B-XH-A + SXH contacts","4 sets + 1 spare",8.00,"small fixed transition PCB; no free male XH cable plug"),
 ("Molex KK-254 locking housings/contacts","22-01-3087/3077 + 08-50-0032","5 sets + spare",9.00,"BTS/IMU/AS5600; add printed clip/tie"),
 ("IR JST-XH junction parts","XHP-2/XHP-3 + headers + contacts","4 sensor ends + spare",4.00,"two emitters and two receivers"),
 ("panel FASTON + ferrules","2.8mm insulated females + E0508","set",4.00,"measure panel tab width before crimp"),
 ("adhesive heat-shrink splice kit","3:1 dual-wall","set",8.00,"staggered solder splices; pull-test each"),
 ("braid, labels, P-clips and cable ties","service-loop/strain-relief kit","set",10.00,"keep encoder/I2C away from motor power"),
]

# ref, exit direction, pin-row distance to inner wall (mm). Official mated
# housing is 13.8 mm; conservative bend radius is 8 mm.
CLEARANCE = [
 ("J5","-Y",34.),("J6","-Y",34.),("J7","-Y",34.),("J8","-Y",34.),
 ("J11","+Y",34.),("J12","+Y",34.),("J13","+Y",34.),
 ("J21","+X closed front",28.),("J22","+X closed front",28.),("J23","+X closed front",28.),
 ("J24","-Y internal",100.2),("J2","-Y internal",109.2),("J30","-Y internal",109.2),
 ("J31","-Y internal",109.2),("J40","-Y internal",73.2),
]

def qty(refs): return len(refs.split(","))

def write_jlc():
 with (ROOT/"p2-100-jlc-bom.csv").open("w",newline="") as f:
  w=csv.writer(f,lineterminator="\n"); w.writerow(["Comment","Designator","Footprint","LCSC Part #"])
  for comment,refs,fp,lcsc,*_ in PARTS: w.writerow([comment,refs,fp,lcsc])
 with (ROOT/"p2-100-jlc-cpl-raw.csv").open(newline="") as src,(ROOT/"p2-100-jlc-cpl.csv").open("w",newline="") as dst:
  r=csv.DictReader(src); w=csv.writer(dst,lineterminator="\n"); w.writerow(["Designator","Mid X","Mid Y","Layer","Rotation"])
  for row in r: w.writerow([row["Ref"],f'{float(row["PosX"]):.4f}mm',f'{float(row["PosY"]):.4f}mm',"Top",f'{float(row["Rot"]):.2f}'])

def write_smd():
 with (ROOT/"p2-100-smd-bom-snapshot.csv").open("w",newline="") as f:
  w=csv.writer(f,lineterminator="\n"); w.writerow(["Populate","Value","Designators","Qty/board","Qty 2 + spares","Qty 5 + spares","Footprint","MPN","LCSC","JLC class snapshot","Public LCSC stock","Unit USD","USD/board","Gate"])
  for comment,refs,fp,lcsc,mpn,cls,stock,price in PARTS:
   n=qty(refs); w.writerow(["YES",comment,refs,n,n*2+max(2,n//5),n*5+max(3,n//4),fp,mpn,lcsc,cls,stock,f"{price:.4f}",f"{n*price:.4f}","public stock PASS; refresh JLC feeder at quote"])
  for comment,refs,fp,lcsc,status in DNP: w.writerow(["NO",comment,refs,0,0,0,fp,"",lcsc,status,"","","",status])

def write_harness():
 with (ROOT/"p2-100-harness-map.csv").open("w",newline="") as f:
  w=csv.writer(f,lineterminator="\n"); w.writerow(["PCB ref","Destination","PA circuits","Used conductors","Cut length mm","Opposite termination","Build instruction","Status"]); w.writerows(HARNESSES)
 harness_items={"JST PA cable housings PAP-03..PAP-15","JST PA pre-crimp lead 203.2 mm","IDC socket 2x25 with strain relief","50-way 28AWG ribbon, per foot"}
 tht=sum((q+s)*p for _,item,_,q,s,_,p,_ in THT if item not in harness_items)
 harness=sum(x[3] for x in HARNESS_MATERIALS)+sum((q+s)*p for _,item,_,q,s,_,p,_ in THT if item in harness_items)
 with (ROOT/"p2-100-tht-harness-bom.csv").open("w",newline="") as f:
  w=csv.writer(f,lineterminator="\n"); w.writerow(["Class","Populate","Item","MPN","Qty","Spare","Supplier/code","Unit EUR ex VAT","Extended EUR ex VAT","Note"])
  for pop,item,mpn,q,s,supplier,p,note in THT: w.writerow(["HARNESS" if item in harness_items else "THT",pop,item,mpn,q,s,supplier,f"{p:.4f}",f"{(q+s)*p:.2f}",note])
  for item,mpn,amount,cost,note in HARNESS_MATERIALS: w.writerow(["HARNESS","YES",item,mpn,amount,"included","mixed authorized suppliers","lot",f"{cost:.2f}",note])
  w.writerow(["TOTAL","","THT total","","","","","",f"{tht:.2f}","ex VAT"]); w.writerow(["TOTAL","","Harness total","","","","","",f"{harness:.2f}","ex VAT"])
 return tht,harness

def write_clearance():
 with (ROOT/"p2-100-jst-clearance.csv").open("w",newline="") as f:
  w=csv.writer(f,lineterminator="\n"); w.writerow(["Ref","Exit direction / wall","Pin-row to inner wall mm","Official mated envelope mm","Bend radius mm","Residual mm","Result"])
  for ref,direction,distance in CLEARANCE:
   residual=distance-21.8; w.writerow([ref,direction,f"{distance:.1f}","13.8","8.0",f"{residual:.1f}","PASS" if residual>=5 else "HOLD"])

def write_cost(tht,harness):
 setup=8.18+1.53; ext=4*3.07; material=sum(qty(r)*p for _,r,_,_,_,_,_,p in PARTS); place=58*.0016
 pcba={}
 with (ROOT/"p2-100-pcba-estimate.csv").open("w",newline="") as f:
  w=csv.writer(f,lineterminator="\n"); w.writerow(["Boards","Setup+stencil USD","Extended setup USD","Material USD","Placement USD","Total USD ex VAT","EUR ex VAT","EUR incl VAT"])
  for boards in (2,5):
   total=setup+ext+boards*(material+place); eur=total*USD_EUR; pcba[boards]=eur
   w.writerow([boards,f"{setup:.2f}",f"{ext:.2f}",f"{boards*material:.2f}",f"{boards*place:.2f}",f"{total:.2f}",f"{eur:.2f}",f"{eur*(1+VAT):.2f}"])
 with (ROOT/"p2-100-final-cost-estimate.csv").open("w",newline="") as f:
  w=csv.writer(f,lineterminator="\n"); w.writerow(["Scenario","Cost line","EUR ex VAT","Basis"])
  for boards in (2,5):
   scenario=f"JLC PCBA qty {boards} + one robot THT/harness (5 fab each PCB)"; rows=[("PCB fabrication: 5 main + 5 adapter",18.,"quote allowance; two separate jobs"),("Economic PCBA main, top side",pcba[boards],"formula estimate"),("Freight Greece",30.,"allowance until no-purchase quote"),("THT connectors + spares",tht,"one robot plus listed spares"),("One robot harness + spares",harness,"cut lengths in harness map")]
   subtotal=sum(v for _,v,_ in rows)
   for name,value,basis in rows: w.writerow([scenario,name,f"{value:.2f}",basis])
   w.writerow([scenario,"Subtotal ex VAT",f"{subtotal:.2f}",""]); w.writerow([scenario,"VAT 24%",f"{subtotal*VAT:.2f}",""]); w.writerow([scenario,"TOTAL incl VAT",f"{subtotal*(1+VAT):.2f}","planning ceiling; final quote may differ"])

def main():
 write_jlc(); write_smd(); write_clearance(); tht,harness=write_harness(); write_cost(tht,harness)

if __name__=="__main__": main()
