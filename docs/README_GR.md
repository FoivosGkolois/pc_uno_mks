# UNO Q → MKS Deterministic Current Runtime V3

## Τι κάνει

Το PC ορίζει τις παραμέτρους και ζητά την έναρξη ενός test.
Η UNO Q εκτελεί μόνη της:

`RAMP UP → HOLD → RAMP DOWN → ZERO`

Η MKS εφαρμόζει το Iq μέσω SimpleFOC και επιβλέπει το hardware.

## Λειτουργικά blocks

```text
PC / GUI
  └─ ρυθμίσεις, START/ABORT/STOP, logs, plots
       │ USB ASCII
UNO Q
  ├─ USB service: εντολές και έξοδος προς GUI
  └─ MKS link task: 100 Hz control, test state machine, watchdogs
       │ binary COBS + CRC16, 230400 baud
MKS ESP32
  └─ encoder, current sensing, FOC, PI, enable/disable, τελικό watchdog
```

### PC / GUI
- Στέλνει τις παραμέτρους του test μία φορά στο `START_TEST`.
- Το Iq ceiling ορίζεται στο ENABLE· κάθε test μπορεί να ζητήσει ίσο ή χαμηλότερο Iq limit.
- Δεν παράγει Iq samples κατά το test.
- Στέλνει μόνο ανεξάρτητο session keepalive όσο ο κινητήρας είναι enabled.
- Το keepalive τρέχει σε background thread και δεν εξαρτάται από drawing/plots.
- Αν χαθεί όλη η PC/USB σύνδεση για πάνω από 1 s, η UNO Q ζητά safe STOP.

### UNO Q
- Ένα high-priority task είναι ο μοναδικός ιδιοκτήτης του `Serial3` προς MKS.
- Στέλνει `CONTROL_CMD` κάθε 10 ms, ανεξάρτητα από USB και GUI.
- Εκτελεί το timed test και το slew.
- STOP έχει προτεραιότητα από κανονικές εντολές.
- ACK/fault/events μπαίνουν σε μικρή FIFO.
- Από telemetry κρατιέται μόνο το νεότερο sample όταν το USB καθυστερεί.

### MKS
- Κρατά SimpleFOC, current PI, AS5600, current sensing και outputs.
- Στο enable περιμένει το πρώτο valid control command έως 500 ms.
- Μετά το πρώτο command, κάνει safe disable αν χαθούν commands για πάνω από 200 ms.
- Το πραγματικό command age αποθηκεύεται στο fault snapshot.
- Startup missed ticks ξεχωρίζουν από runtime missed ticks.

## Κανονική σειρά

1. Connect και safe synchronization.
2. Configuration και FOC initialization.
3. Το init τελειώνει με motor disabled.
4. Enable στο `Iq = 0`.
5. START TEST με effort, slew, Iq limit και hold duration.
   Το `TEST_STARTED` ανακοινώνεται μόνο όταν σταλεί επιτυχώς το πρώτο control frame του test.
6. Η UNO Q εκτελεί ramp-up, hold, ramp-down και zero.
7. Τα plots τρέχουν μόνο από `TEST_STARTED` έως `TEST_COMPLETE/ABORTED`.
8. STOP/fault οδηγεί σε άμεσο zero + disable.

## Ασφαλή defaults

- Motor output disabled στο boot.
- FOC period default/minimum: 500 µs.
- Effort default: 0.
- Hold duration αφορά μόνο τον χρόνο στον στόχο.
- Telemetry δεν μπορεί να καθυστερήσει το 100 Hz control.
- Το binary framing και τα υπάρχοντα telemetry fields διατηρούνται.

## Εκτέλεση

1. `00_INSTALL.bat`
2. `02_RUN_TESTS.bat`
3. Upload MKS firmware.
4. Upload UNO Q gateway firmware.
5. `01_RUN_GUI.bat`
6. Ακολούθησε το `HARDWARE_TEST_ORDER_GR.txt`.
