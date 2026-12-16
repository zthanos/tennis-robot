# P2-104 — Pi console, physical sensors και έλεγχος ρυθμών

τι διαφέρει από το αναμενόμενο: το 7,9 Hz του web consumer δεν ήταν
πτώση της συχνότητας του C1. Ανεξάρτητη μέτρηση του `/scan` έδωσε
10,01 Hz, 720 σημεία και κανένα κενό στα timestamps. Οι ρυθμοί κάμερας
επηρεάζονταν από τη διαδρομή DDS/consumer. Το προσωρινό launch μέσω SSH
επίσης έκρυβε πρόβλημα που εμφανιζόταν όταν οι ίδιοι κόμβοι έτρεχαν ως
systemd service και έκλειναν τα SSH sessions.

## Περιβάλλον και μέθοδος

Pi `tennisserver`, Ubuntu 24.04 arm64/Jazzy, τέσσερις Cortex-A76 πυρήνες.
Οι αισθητήρες είναι στον πάγκο, απευθείας στο Pi. OAK-D-Lite FF:
MXID `19443010F1FA895A00`, runtime `03e7:f63b`, USB `SUPER` / 5000M.
C1: σταθερό CP2102N by-id path από το `real_sensors.launch.py`, 460800 baud.

Κάθε συγκριτικό έχει 20 s warm-up. Το `pidstat` δίνει CPU ανά process,
με 100% = έναν πυρήνα. Το `mpstat all` δίνει συνολική CPU, με 100% =
και τους τέσσερις πυρήνες. Οι μετρήσεις CPU δεν προσθέτουν ROS image
subscribers. Το `sample_sensor_snapshot.py` διαβάζει το υπάρχον snapshot
ανά δευτερόλεπτο, καταγράφοντας τους κυλιόμενους ρυθμούς και τη φρεσκάδα.
Τα αναφερόμενα ελάχιστα είναι ελάχιστα αυτών των κυλιόμενων εκτιμήσεων.

Για ανεξάρτητο έλεγχο timestamps χρησιμοποιείται το `probe_sensor_rates.py`
με `raw=True`: διαβάζει το serialized Header.stamp και αποσειριοποιεί μόνο
το πρώτο μήνυμα κάθε stream. Το αρχικό probe που αποσειριοποιούσε πέντε
ολόκληρα Image/Scan streams πρόσθετε φορτίο και εμφάνιζε επιπλέον απώλειες
στον ίδιο τον μετρητή· δεν χρησιμοποιείται για να τεκμηριώσει ρυθμό publisher.

## Μία αλλαγή κάθε φορά

- Ένα snapshot thread, αρχικό Fast DDS transport, 30 s: μέσοι
  C1/RGB/depth **10,01 / 27,93 / 25,46 Hz**, συνολική CPU **33,77%**.
  Δεν αναπαράχθηκε σταθερά το αρχικό 7,9 / 19 / 14 στο καθαρό συγκριτικό.
- Μόνο αλλαγή σε τέσσερα snapshot threads, ίδιο transport, 30 s: μέσοι
  **10,02 / 26,80 / 16,73 Hz**, CPU **32,20%**. Το depth έφτασε
  έως **12,50 Hz**. Το multithreading δεν αποτελεί αξιόπιστη λύση.
- Τέσσερα threads με UDP-only transport, πραγματικό web polling, 60 s:
  μέσοι **10,01 / 31,07 / 30,47 Hz**, ελάχιστα
  **9,86 / 30,22 / 29,22 Hz**, CPU **42,61%**, μηδέν stale δείγματα.
- Επαναφορά σε ένα thread, διατήρηση UDP-only, 60 s:
  μέσοι **10,01 / 29,93 / 30,59 Hz**, ελάχιστα
  **9,78 / 28,70 / 29,69 Hz**, CPU **35,90%**, μηδέν stale δείγματα.
  Αυτή είναι η τελική προεπιλογή.

Τελικός έλεγχος της ίδιας προεπιλογής ως systemd service, με εκκίνηση από
το web και 30 s πραγματικού HTTP polling: μέσοι C1/RGB/depth
**10,02 / 30,49 / 30,94 Hz**, ελάχιστα **9,99 / 29,33 / 30,23 Hz**,
μηδέν stale δείγματα. Η σελίδα επιβεβαιώθηκε live και μετά το SSH logout.
Μετά τις δοκιμές οι αισθητήρες σταμάτησαν από το κουμπί.

Στην τελευταία μέτρηση το CPU ανά process ήταν: C1 **5,12%**,
OAK driver **31,59%**, Python contract adapter **59,87%** και snapshot
**33,83%** ενός πυρήνα. Το συνολικό idle ήταν **64,10%**, περίπου
2,56 διαθέσιμοι πυρήνες. Αυτό δείχνει διαθέσιμο περιθώριο, όχι μετρημένη
επίδοση με μελλοντικά YOLO/SLAM/Nav2 να τρέχουν ταυτόχρονα.

Με το ίδιο UDP launch αλλά χωρίς snapshot, 30 s: συνολική CPU **23,59%**,
idle **76,41%**. CPU ανά process: C1 **3,87%**, OAK driver **31,13%**,
adapter **48,63%** ενός πυρήνα. Το snapshot προσθέτει περίπου 12,31
ποσοστιαίες μονάδες στη συνολική χρήση, μαζί με το επιπλέον serialization
και transport των streams προς τον web consumer.

Ο ανεξάρτητος serialized probe με πλήρες UDP launch έδωσε raw OAK source
timestamps **31,256 Hz** και στα δύο streams, χωρίς source gaps,
canonical RGB/depth περίπου **30,55 / 30,70 Hz** και C1 **10,005 Hz**,
720 σημεία, χωρίς κενά. Υπήρχαν μικρές απώλειες στον canonical consumer,
όχι πτώση του C1 στον οδηγό ή ένδειξη USB2.

## Γιατί UDP-only στην υπηρεσία

Με το αρχικό transport, η υπηρεσία παρέμενε active αλλά τα streams γίνονταν
stale. Τα DDS endpoints παρέμεναν ορατά, ενώ τα Fast DDS shared-memory
αρχεία είχαν αφαιρεθεί από το `/dev/shm`. Το logind έχει `RemoveIPC=yes`
και καταγράφηκαν logout του χρήστη. Αυτό είναι συμβατό με αφαίρεση των
login-scoped IPC αντικειμένων ενός system service που τρέχει ως ο ίδιος
non-root χρήστης. Δεν έγινε tracing του εσωτερικού μηχανισμού του Fast DDS.

Η δοκιμή μόνο με `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` απέτυχε επίσης
και ανακλήθηκε. Ο sensor launcher θέτει πλέον μόνο για τους δικούς του
κόμβους `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`. Δεν αλλάζει logind, middleware
άλλων launches ή τη δικτύωση του Pi. Η υπηρεσία συνέχισε να δίνει live
δεδομένα μετά το κλείσιμο των SSH sessions.

## Χρήση και υπηρεσίες

- Η `tennis-robot-console.service` είναι enabled στο boot και τρέχει ως
  `thanos` στη θύρα 8081. Η ενεργοποίηση ελέγχθηκε χωρίς reboot του Pi.
- Η `tennis-robot-sensors.service` είναι εγκατεστημένη και disabled στο boot.
  Εκκινεί/σταματά από το κουμπί της σελίδας Sensors. Το Stop περιμένει
  καθαρό shutdown των drivers και ελευθέρωση USB/serial.
- Το polkit rule επιτρέπει μόνο `start`/`stop`, μόνο για αυτή τη μονάδα,
  μόνο στον `thanos`. Έλεγχοι με `pkcheck` για τον console process έδωσαν
  allow για start/stop, authentication-required για restart και άλλη μονάδα.
  Δεν προστέθηκε κανόνας sudo.
- Diagnostics: links από το hostname του browser, `RUNNING (manual)` για
  listening ports χωρίς active service, intake bench ως legacy.
- Το `/dev/ttyACM0` απουσίαζε. Η κονσόλα εμφανίζει τους owners διαβάζοντας
  `/proc`, χωρίς να ανοίγει τη serial. Και τα δύο Mega panels ήδη έχουν
  `exclusive=True`· δεν εγκαταστάθηκε ή ξεκίνησε legacy intake service.

RGB/depth topics: **640×480**, ονομαστικά **31,25 Hz**, `rgb8` και `32FC1`
μέτρα, σύμφωνα με το sensor topic contract. Το web preview ανανεώνεται
περίπου 1 Hz και εμφανίζει χωριστά τον μετρημένο ρυθμό των ROS streams.
Το physical RGB preview δεν φορτώνει annotations από αποθηκευμένη
κατάσταση προσομοίωσης. Όταν τα δεδομένα λείπουν ή παλιώσουν,
εμφανίζεται «ΔΕΝ ΣΥΝΔΕΘΗΚΕ» με αιτία.

Δεν άλλαξε firmware, YOLO/perception pipeline ή ρύθμιση μοτέρ του ρομπότ.
Regression tests στο Pi: **32 passed**. Έγιναν επίσης JavaScript syntax
check, shell syntax checks, build `tennis_robot` και systemd unit verification.
