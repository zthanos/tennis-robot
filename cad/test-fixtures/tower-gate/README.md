# Tower-gate regression fixture

Το `ramp_entry_launcher_pusher_v2a_failed.stl` είναι byte-for-byte αντίγραφο
του αποτυχημένου pusher v2a από το commit `d50675a2` (Git blob
`2b088bffafedb0795576576f5d73651e9d3dfe09`). Στην πραγματική X-up
orientation τυπωνόταν ως χωριστοί ψηλοί πύργοι και απέτυχε επανειλημμένα με
spaghetti πριν αντικατασταθεί από το v2b.

Το fixture είναι αρνητικό: κάθε έκδοση του tower gate πρέπει να το απορρίπτει.
Δεν είναι ενεργό print candidate και δεν πρέπει να τυπωθεί.

Έλεγχος:

```bash
bash cad/test-fixtures/tower-gate/check-regression.sh
```
