# P2-100 — Φάση 3b: τελικό fabrication gate πριν από παραγγελία

## Τι διαφέρει από το αναμενόμενο

Η προτιμώμενη **Επιλογή 1** για το Mega adapter χωρά, αλλά όχι με ejectors.
Το τελικό J1 είναι κατακόρυφο shrouded box header `Würth 61205021621`, χωρίς
ejectors, με keyed IDC socket/strain relief `61205023021` και ανεξάρτητο
clip ή δεματικό στο tray. Το συντηρητικό stack είναι **46,7 mm** μέσα στα
διαθέσιμα περίπου **52 mm**, άρα μένει **5,3 mm**. Η εναλλακτική daughterboard
δεν χρειάζεται.

Το `C5116450` δεν τεκμηριώθηκε ως διαθέσιμο JLC feeder. Το δημόσια διαθέσιμο
`C5182057` είναι ηλεκτρικός υποψήφιος, αλλά δημόσιο LCSC stock δεν ισοδυναμεί
με επιβεβαίωση feeder της JLC. Για αυτό τα `D101…D112` μένουν **DNP στο Rev 1**.
Το F2/F3 κλειδώνει στο εγκεκριμένο **0,20 A `C220145`**.

Τα JST PA footprints διορθώθηκαν από το επίσημο `SxxB-PASK-2` drawing:
σήματα pitch 2,00 mm, drill 0,80 mm και δύο locating pegs drill 1,20 mm στις
επίσημες θέσεις. Η αλλαγή απαίτησε νέο routing της κύριας PCB. Και οι δύο
πλακέτες είναι πλέον routed, με **DRC 0 / unconnected 0** και δύο ανεξάρτητα
Gerber ZIP.

Το τελικό συνολικό κόστος παραμένει **planning estimate, όχι δεσμευτικό
quote**, επειδή η απαίτηση «κανένα upload» δεν επιτρέπει να επιβεβαιωθούν
JLC feeder stock, PCB price και μεταφορικά. Τα δημόσια LCSC stocks έχουν
καταγραφεί· η τελική feeder επιβεβαίωση είναι ρητό quote gate.

## Αποφάσεις πλακετών

### Κύρια PCB

- 80×120×1,6 mm, δύο στρώσεις, χωριστή παραγγελία.
- GND pour σε F.Cu και B.Cu, με stitching vias.
- JST PA side-entry THT ανά προορισμό, μεγάλα labels και pin-1 marks.
- J1 horizontal IDC 2×25 προς την πλευρά ribbon.
- Όλα τα populated SMD στην F.Cu για Economic PCBA μίας όψης.
- `C101…C110`, `D101…D112`, `F4`, `R120…R123` DNP.
- BTS bodge/test pads για D5/D6/D30, D9/D10/D31 και D44/D45/D40.

### Mega adapter

- Mega-R3 outline, πλήρη D0…D53, POWER και A0…A15 long-tail headers.
- Χρήση των 5V/GND της διπλής D22…D53 σειράς.
- Και τα δύο ICSP 2×3 μένουν ανοικτά· διατηρούνται οι Mega shield M3 οπές.
- A0…A14 στα J1 pins 36…50· A15 σε τοπικό reserved test pad.
- Vertical keyed shrouded `61205021621` χωρίς ejectors.
- `61205023021` socket με strain relief και εξωτερικό tray retention.
- Συντηρητική στοίβα: case 18,0 + shield headers 12,0 + PCB 1,6 + IDC 9,1
  + ribbon bend 6,0 = **46,7 mm**.
- Το 12 mm shield stack κρατά την adapter PCB πάνω από το USB-B. Πριν από
  παραγγελία απαιτείται φυσικό dry-fit 1:1, επειδή το πραγματικό Mega case και
  το long-tail header lot έχουν ανοχές που δεν περιγράφονται πλήρως στο CAD.

## DRC, Gerbers και JLC αρχεία

- `p2-100-drc.rpt`: 0 violations, 0 unconnected.
- `p2-100-mega-adapter-drc.rpt`: 0 violations, 0 unconnected.
- `p2-100-main-gerbers-drill.zip`: κύρια PCB.
- `p2-100-mega-adapter-gerbers-drill.zip`: Mega adapter.
- `p2-100-jlc-bom.csv`: μόνο populated SMD.
- `p2-100-jlc-cpl.csv`: 29 SMD placements, όλα Top.
- `p2-100-smd-bom-snapshot.csv`: quantities, spares, public LCSC stock και
  τιμή ανά γραμμή.

Δεν προτείνεται panelization: τα δύο σχέδια έχουν διαφορετικό outline,
διαφορετική συναρμολόγηση και διαφορετικό re-order risk. Παραμένουν δύο
ξεχωριστά jobs/ZIP.

## JST PA fit και τοιχώματα logic box

Το επίσημο drawing δίνει mated PAP envelope **13,8 mm** από το rear datum.
Ο έλεγχος χρησιμοποιεί επιπλέον συντηρητική ακτίνα καλωδίου **8 mm**.
Η πλήρης αριθμητική ανά connector βρίσκεται στο `p2-100-jst-clearance.csv`.

- Encoder πλευρά −Y: 34,0 − 21,8 = **12,2 mm PASS**.
- Sensor πλευρά +Y: 34,0 − 21,8 = **12,2 mm PASS**.
- BTS προς τον κλειστό μπροστινό τοίχο +X: 28,0 − 21,8 = **6,2 mm PASS**.
- Τα J2/J24/J30/J31/J40 εξέρχονται προς εσωτερικό aisle/rear opening και
  έχουν υπόλοιπο 51,4…87,4 mm.

Το +X είναι το μικρότερο clearance. Τα καλώδια BTS πρέπει να λυγίσουν προς
το κεντρικό aisle και να δεθούν πριν τοποθετηθεί το upper tray.

## P2-97g fit και insertion sweep

Το main-board envelope παραμένει 80×120 mm, underside Z+68,4 και populated
height κάτω από 9,5 mm. Για το Mega χρησιμοποιήθηκε stepped envelope αντί
ενός υπερσυντηρητικού πλήρους κουτιού: case, adapter stack και τοπικό IDC/ribbon
envelope. Το πλήρες `export-p297g.sh` πέρασε:

- lower continuous insertion sweep: **0,000000000 mm³**,
- upper continuous insertion sweep: **0,000000000 mm³**,
- όλα τα P2-97g printability/scene gates PASS.

## Harness — μήκη και τερματισμοί

Το `p2-100-harness-map.csv` είναι η πηγή κατασκευής. Τα μήκη είναι cut lengths
με service loop από το CAD route· πριν το τελευταίο crimp γίνεται string-fit
πάνω στο πραγματικό robot. Δεν μειώνεται το strain-relief allowance.

- J2 panel: 350 mm, insulated FASTON στα πραγματικά tabs.
- J5/J7 front encoders: 1100 mm. J6/J8 rear: 600 mm.
- J11 MPU6050: 800 mm. J12 AS5600: 900 mm.
- J13 IR trunk: 1100 mm και δύο τοπικά branches 250 mm.
- J21/J22/J23 BTS: 300 mm έκαστο.
- J31 external regulated 5 V: 300 mm, bootlace ferrules.
- J30: 900 mm provisional, αλλά opposite end **HOLD** μέχρι να επιλεγεί ο
  πραγματικός flywheel controller.
- J24/J40: DNP, χωρίς harness στο Rev 1.

Στα FIT0403 χρησιμοποιείται το γνήσιο εξαπολικό JST-XH interface: οι θέσεις
3…6 είναι GND/5V/A/B, ενώ 1…2 παραμένουν αποκλειστικά motor power. Επειδή το
XH είναι wire-to-board, το extension χρησιμοποιεί ασφαλισμένο μικρό transition
με `XHP-6` + `B6B-XH-A`, όχι πρόχειρο male Dupont. Στα BTS/GY-521/AS5600
χρησιμοποιείται Molex KK-254 housing και μηχανικό clip/δεματικό. Ο RR έχει
αντιμετάθεση A/B μόνο στο harness, όπως έδειξε το bench test.

Το πλήρες procurement BOM βρίσκεται στο `p2-100-tht-harness-bom.csv`. Τα PA
PCB ends γίνονται με genuine `APAPA22K203` pre-crimps, κομμένα στη μέση και
ματισμένα με staggered 3:1 adhesive heat-shrink. Κάθε μάτιση περνά pull test
και continuity/pin-map πριν από σύνδεση.

## Stock και PCBA

Το populated SMD BOM έχει 29 placements. Public LCSC stock snapshots υπάρχουν
για όλες τις populated γραμμές: `C4747974`, `C49678`, `C2297`, `C70070`,
`C220145`, `C17710`, `C17802`, `C17557`, `C17477`, `C17520`. Η JLC feeder
κατάσταση δεν μπορεί να επιβεβαιωθεί χωρίς quote/upload· πρέπει να ανανεωθεί
στο τελικό gate. Το ESD μένει DNP ακριβώς για να μην εξαρτάται το Rev 1 από
μη επιβεβαιωμένο feeder.

Η formula estimate για Economic PCBA είναι:

- qty 2 main boards: **€19,98 χωρίς / €24,78 με ΦΠΑ**,
- qty 5 main boards: **€21,57 χωρίς / €26,75 με ΦΠΑ**.

Δεν περιλαμβάνει PCB fabrication, freight, THT ή harness.

## Συνολικό κόστος

Το `p2-100-final-cost-estimate.csv` έχει όλες τις γραμμές. Για ένα robot,
με fabrication minimum 5 τεμάχια από κάθε PCB, JLC PCBA quote quantity 2,
ένα πλήρες THT set/harness, allowance €30 για αποστολή και ΦΠΑ 24%:

- PCB fabrication allowance: €18,00 χωρίς ΦΠΑ,
- PCBA main qty 2: €19,98,
- μεταφορικά allowance: €30,00,
- THT connectors + spares: €45,82,
- ένα πλήρες harness + spares: €91,90,
- **σύνολο €205,69 χωρίς / €255,06 με ΦΠΑ**.

Με PCBA qty 5 το αντίστοιχο planning total είναι **€257,04 με ΦΠΑ**. Η
διαφορά είναι μικρή επειδή setup/stencil/extended fees κυριαρχούν. Τα €18 και
€30 είναι ρητά allowances, όχι προσφορά κατασκευαστή.

## Renders

![Κύρια PCB — top](../../hardware/pcb/p2-100/renders/p2-100-main-top.png)

![Κύρια PCB — bottom](../../hardware/pcb/p2-100/renders/p2-100-main-bottom.png)

![Mega adapter — top](../../hardware/pcb/p2-100/renders/p2-100-mega-adapter-top.png)

![Mega adapter — bottom](../../hardware/pcb/p2-100/renders/p2-100-mega-adapter-bottom.png)

Τα custom JST footprints δεν έχουν STEP model, άρα τα renders είναι έλεγχος
board/copper/silkscreen και όχι photorealistic connector proof.

## Τελικό gate

**STOP — ΚΑΜΙΑ ΠΑΡΑΓΓΕΛΙΑ / ΚΑΝΕΝΑ UPLOAD.** Πριν δοθεί εντολή:

1. ανθρώπινος copper review και εκτύπωση 1:1 και των δύο boards,
2. πραγματικό dry-fit Mega case + 12 mm headers + USB-B + IDC + ribbon,
3. πραγματικό JST plug fit στην οριακή +X BTS πλευρά,
4. string-fit όλων των harness routes πριν τα opposite-end crimps,
5. JLC no-purchase quote για feeder stock, PCB price, shipping και VAT,
6. επιλογή πραγματικού flywheel controller πριν τερματιστεί το J30.

Πηγές: [JST PA official drawing](https://www.jst-mfg.com/product/pdf/eng/ePA-F.pdf),
[Würth 61205021621 drawing](https://www.we-online.com/components/products/datasheet/61205021621.pdf),
[Würth 61205023021 drawing](https://www.we-online.com/components/products/datasheet/61205023021.pdf),
[DigiKey APAPA22K203](https://www.digikey.gr/en/products/detail/jst-sales-america-inc/APAPA22K203/9917383),
[DigiKey IDC socket](https://www.digikey.gr/en/products/detail/w%C3%BCrth-elektronik/61205023021/4846956),
[DigiKey ribbon](https://www.digikey.gr/en/products/detail/3m/3365-50-300SF/15256),
[JLCPCB PCBA pricing](https://jlcpcb.com/help/article/pcb-assembly-price).
