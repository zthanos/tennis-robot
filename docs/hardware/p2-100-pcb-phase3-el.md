# Τι διαφέρει από το αναμενόμενο

Η κύρια PCB ολοκληρώθηκε ως routed σχέδιο 80×120 mm και περνά ανεξάρτητο
KiCad DRC με **0 violations / 0 unconnected pads**. Το Mega adapter όμως **δεν
είναι κατασκευάσιμο με όλους τους ζητούμενους περιορισμούς ταυτόχρονα**: ο
right-angle IDC 2×25 με ejectors έχει courtyard περίπου 83,96×18,78 mm και,
μέσα στο περίγραμμα του Mega R3, συγκρούεται με τα πλήρη D0…D53/POWER/A0…A15
headers, το κεντρικό ICSP ή τις οπές στήριξης. Το placement study καταγράφει
7 DRC violations και 59 unrouted connections. Για αυτό **δεν δημιουργήθηκε
Gerber ZIP του adapter και δεν επιτρέπεται παραγγελία**.

Επιπλέον διαφορές/εκκρεμότητες πριν από παραγγελία:

- το F2 του schematic είναι προκαταρκτικό 0,15 A, αλλά ο διαθέσιμος 1206
  υποψήφιος της λίστας είναι 0,20 A (`C220145`)· χρειάζεται ηλεκτρική έγκριση,
- η διαθεσιμότητα του `C5116450` ESD array δεν επιβεβαιώθηκε από τη δημόσια
  LCSC σελίδα και παραμένει **HOLD**, παρότι το footprint/pin mapping έχει
  ελεγχθεί έναντι του datasheet,
- τα SMD parts με ένδειξη `Basic/verify` πρέπει να ξαναελεγχθούν στην ίδια την
  JLC βιβλιοθήκη τη στιγμή του quote· η LCSC διαθεσιμότητα δεν εγγυάται JLC
  feeder availability,
- τα Phase 2 schematics γράφουν `BxxB-PASK-1` (top-entry), ενώ το layout
  υλοποιεί το ζητούμενο **side-entry `SxxB-PASK-2`**. Απαιτείται σύγκριση του
  τελικού JST drawing με τα custom footprints πριν το fabrication gate.

## Απόφαση που απαιτείται για το Mega adapter

Προτείνεται κατά σειρά:

1. **κατακόρυφος IDC 2×25** στον adapter, αν το πραγματικό ribbon bend χωρά
   στο όριο των ~31 mm,
2. μικρή ανεξάρτητη IDC daughterboard με μηχανική αντιστήριξη,
3. μεγαλύτερος adapter/carrier έξω από το Mega outline,
4. αφαίρεση μέρους των full-shield headers, μόνο αν αλλάξει η απαίτηση.

Δεν προτείνεται panel. Οι δύο πλακέτες έχουν διαφορετικό μηχανικό ρίσκο και
διαφορετική κατάσταση ωριμότητας· χρειάζονται ξεχωριστά σχέδια/ZIP και
ανεξάρτητο re-order. Σήμερα μόνο η κύρια PCB έχει fabrication outputs.

## Κύρια PCB — αποτέλεσμα layout

- 80×120 mm, 2 layers, 1,6 mm, οπές 75×115 mm.
- J1 horizontal IDC 2×25 στη ribbon πλευρά, με pin-1 σήμανση.
- JST PA side-entry THT ανά προορισμό, με διαφορετικό pin count.
- Ζώνες encoders, BTS, sensors, user/5V και μεγάλα labels.
- Test point για κάθε routed signal και GND ανά ζώνη.
- Bodge/test pads στις BTS γραμμές D5/D6/D30, D9/D10/D31 και D44/D45/D40.
- Όλα τα populated SMD στην F.Cu. Τα THT connectors/jumper παραμένουν για
  χειροκόλληση.
- `C101…C110`, `F4`, `R120…R123` έχουν σημειωθεί DNP και εξαιρούνται από CPL.
- A0…A14 αντιστοιχούν στα ελεύθερα J1 pins 36…50. Το A15 μένει τοπικό στον
  adapter· αυτή είναι η προτεινόμενη χρήση των reserved pins.
- Τα τέσσερα encoder headers είναι ίδια. Η φορά RR λύνεται στο harness ή σε
  μελλοντική firmware ρύθμιση, όχι με διαφορετικό PCB pinout.

Η αυτόματη δρομολόγηση της κύριας PCB έχει 210 vias και είναι πυκνή. Παρότι
το KiCad DRC είναι καθαρό, απαιτείται οπτικός copper review από άνθρωπο πριν
δοθεί για παραγωγή.

## DRC και κατασκευαστικά αρχεία

- Κύρια: `p2-100-drc.rpt` — 0 violations, 0 unconnected.
- Adapter: `p2-100-mega-adapter-drc.rpt` — 7 violations, 59 unconnected,
  placement study μόνο.
- Κύρια Gerbers/drill: `p2-100-main-gerbers-drill.zip`.
- JLC BOM/CPL: `p2-100-jlc-bom.csv`, `p2-100-jlc-cpl.csv`.
- Αναλυτικό SMD snapshot: `p2-100-smd-bom-snapshot.csv`.
- THT/harness snapshot: `p2-100-tht-harness-bom-snapshot.csv`.
- Το `MEGA-ADAPTER-NOT-FOR-FAB.md` είναι το ρητό stop marker του adapter.

## P2-97g fit και insertion gate

Το υπάρχον P2-97g scene χρησιμοποιεί το ακριβές envelope 80×120 mm,
underside Z+68,4 και top allowance 9 mm. Το ψηλότερο επιλεγμένο populated
SMD είναι το `C4747974`, 7,7 mm, άρα μένει κάτω από το όριο 9,5 mm. Το πλήρες
`export-p297g.sh` πέρασε:

- `P297G_CONTINUOUS_SWEEP lower = 0 mm³`,
- `P297G_CONTINUOUS_SWEEP upper = 0 mm³`,
- όλα τα STL printability gates PASS.

Αυτό επιβεβαιώνει το εξωτερικό tray envelope, όχι το εσωτερικό collision του
IDC με τα Mega headers. Ο πραγματικός side-entry JST mating/bend και το
ribbon service loop παραμένουν φυσικός έλεγχος πρωτοτύπου.

## BOM, τιμές και διαθεσιμότητα — snapshot 2026-12-13

Η λεπτομέρεια ανά γραμμή, ποσότητες για 2/5 boards και spares βρίσκεται στο
`p2-100-smd-bom-snapshot.csv`. Κύριες επιλογές:

- `C49678`, 100 nF 50 V X7R 0805: 9.415.140 LCSC stock snapshot, Basic.
- `C2297`, green LED 0805: 2.763.300 stock snapshot, Basic.
- `C4747974`, 220 µF 25 V, Ø6,3×7,7 mm: 87.810 stock snapshot, Extended.
- `C70070`, PTC 0,25 A/30 V 1206: 107.320 stock snapshot, Extended.
- `C220145`, PTC 0,20 A/30 V 1206: 19.030 stock snapshot, Extended.
- `C17802`, 68 Ω 0805: 126.200 stock snapshot, Extended.
- `C5116450`, quad ESD SOT-353: **stock unverified — HOLD**.

Οι τιμές είναι snapshot και όχι καλάθι αγοράς. Τα parts που θα τοποθετήσει η
JLC δεν χρειάζεται να αγοραστούν στα LCSC MOQ. Για το harness, 50 τεμάχια
`APAPA22K203` είναι €13,36 χωρίς ΦΠΑ στο break των 50. Δύο `61205023021`
IDC sockets και ένα foot `3365/50` ribbon προσθέτουν €5,60 χωρίς ΦΠΑ. Το
επιβεβαιωμένο μερικό σύνολο είναι **€18,96 χωρίς / €23,51 με ΦΠΑ 24%**, πριν
από JST housings/headers, adapter headers και μεταφορικά. Δεν δίνεται ψευδές
τελικό σύνολο THT: ο απαιτούμενος right-angle eject-latch header
`71978-150LF` είναι active αλλά χωρίς stock στους εξουσιοδοτημένους
διανομείς, και η τελική αρχιτεκτονική adapter δεν έχει αποφασιστεί.

## Εκτίμηση JLCPCB Economic PCBA

Η εκτίμηση αφορά μόνο την κύρια PCB, μονή όψη SMD, χωρίς PCB fabrication,
μεταφορικά και δασμούς. Χρησιμοποιεί setup $8,18, stencil $1,53,
$3,07 ανά γνωστό Extended type, $0,0016 ανά solder joint και το LCSC material
snapshot. Δεν έγινε upload, άρα δεν είναι δεσμευτικό quote.

| Ποσότητα | Εκτίμηση χωρίς ΦΠΑ | Με ΦΠΑ 24% | Worst case αν 4 `verify` lines είναι Extended | Worst case + ΦΠΑ |
|---:|---:|---:|---:|---:|
| 2 | $28,16 | $34,92 | $40,44 | $50,15 |
| 5 | $32,81 | $40,68 | $45,09 | $55,91 |

Οι ακριβείς παραδοχές είναι στο `p2-100-pcba-estimate.csv`. Το τελικό quote
μπορεί να γίνει μόνο μετά την απόφαση adapter και το final JLC library check.

## Renders

![Κύρια PCB — top](../../hardware/pcb/p2-100/renders/p2-100-main-top.png)

![Κύρια PCB — bottom](../../hardware/pcb/p2-100/renders/p2-100-main-bottom.png)

![Mega adapter placement study — NOT FOR FAB](../../hardware/pcb/p2-100/renders/p2-100-mega-adapter-placement-top-NOT-FOR-FAB.png)

Τα custom JST footprints δεν έχουν συσχετισμένο STEP model, επομένως τα
renders είναι αξιόπιστα για board/copper/silkscreen geometry αλλά όχι πλήρες
photorealistic connector clearance.

## Τελικό gate

**STOP — ΚΑΜΙΑ ΠΑΡΑΓΓΕΛΙΑ / ΚΑΝΕΝΑ UPLOAD.** Πριν επιτραπεί fabrication:

1. επιλογή λύσης για το Mega adapter,
2. νέο adapter layout με DRC 0 και Gerber ZIP,
3. επιβεβαίωση F2 0,15 A ή έγκριση αλλαγής σε 0,20 A,
4. in-stock JLC check του ESD και όλων των `Basic/verify` lines,
5. JST footprint check με το τελικό `SxxB-PASK-2` drawing,
6. ανθρώπινος copper review και εκτύπωση 1:1 για connector/tray fit.

Πηγές τιμών/τεχνικών στοιχείων: [JLCPCB PCBA pricing](https://jlcpcb.com/help/article/pcb-assembly-price),
[LCSC C49678](https://www.lcsc.com/product-detail/C49678.html),
[LCSC C220145](https://www.lcsc.com/product-detail/C220145.html),
[LCSC C4747974](https://www.lcsc.com/product-detail/C4747974.html),
[DigiKey APAPA22K203](https://www.digikey.gr/en/products/detail/jst-sales-america-inc/APAPA22K203/9917383),
[DigiKey 3365/50](https://www.digikey.gr/en/products/detail/3m/3365-50-300/1107240),
[Amphenol 71978-150LF](https://www.amphenol-cs.com/product/71978150lf.html).
