COMPACT TELEMETRY + DUAL-LINK TRACE — PATCH 3

BASELINE
- UNOQ_MKS_GUI_RUNTIME_V3_DETERMINISTIC_FULL(1)
- Με εφαρμοσμένο το USB_LINE_ATOMIC_PATCH_2

ΣΤΟΧΟΣ ΤΟΥ PATCH
1. Να αφαιρεθεί το bottleneck της UNO Q -> PC τηλεμετρίας.
2. Να καταγράφονται καθαρά και ξεχωριστά οι δύο δίαυλοι:
   - PC <-> UNO Q
   - UNO Q <-> MKS
3. Να διατηρηθεί πλήρως ανεξάρτητο το 100 Hz control path UNO Q -> MKS.

ΤΙ ΑΛΛΑΖΕΙ
- MKS -> UNO Q basic telemetry στα 100 Hz, compact binary:
  sequence | timestamp | Iq target | Iq measured | Id | fault
- UNO Q -> PC telemetry ως compact binary frames με COBS + CRC16.
- Τα σπάνια PC commands / ACK / events παραμένουν ASCII.
- Το PC αποθηκεύει όλα τα telemetry samples, αλλά ανανεώνει το GUI στα 20 Hz.
- Νέα logs:
  pc_uno_trace.csv
  uno_mks_trace.csv
- Diagnostic summary 1 Hz με sequence gaps, CRC/decode/TX errors, control gap και counters.
- Fixed-size buffers μόνο. Δεν υπάρχει dynamic memory στη νέα embedded ροή.
- Δεν υπάρχει delay(), flush(), busy-wait ή loop αναμονής στο runtime transport.

ΔΕΝ ΑΛΛΑΖΕΙ
- FOC / PI controller
- motor init
- ramp / hold / ramp-down
- timed-test state machine
- watchdog policy
- effort/current control timing
- motor behavior

ΑΚΡΙΒΕΙΣ ΟΔΗΓΙΕΣ
Αντέγραψε τα αρχεία του ZIP πάνω στον υπάρχοντα φάκελο, κρατώντας ακριβώς τις ίδιες σχετικές διαδρομές.

MKS — αντικατάσταση και νέο upload:
- firmware/MKS_UART_SLAVE_STEP1/BinaryLinkProtocol.h
- firmware/MKS_UART_SLAVE_STEP1/MKS_UART_SLAVE_STEP1.ino

UNO Q — αντικατάσταση/προσθήκη και νέο upload:
- firmware/UNOQ_UART_MASTER_STEP1/BinaryLinkProtocol.h
- firmware/UNOQ_UART_MASTER_STEP1/PcBinaryProtocol.h  [ΝΕΟ]
- firmware/UNOQ_UART_MASTER_STEP1/UNOQ_UART_MASTER_STEP1.ino

PC — αντικατάσταση/προσθήκη:
- pc/app.py
- pc/binary_stream_protocol.py  [ΝΕΟ]
- pc/config_model.py
- pc/serial_client.py
- pc/session_logger.py
- pc/static_check.py
- config/user_settings.json

Tests — αντικατάσταση/προσθήκη:
- pc/tests/test_binary_stream_protocol.py  [ΝΕΟ]
- pc/tests/test_config.py
- pc/tests/test_logger.py
- pc/tests/test_runtime_safety_contract.py
- pc/tests/unoq_gateway_host_compile.cpp

ΠΡΟΣΟΧΗ
- Αυτή τη φορά χρειάζεται upload ΚΑΙ στην MKS ΚΑΙ στην UNO Q, επειδή αλλάζει το internal telemetry frame.
- Μην αντιγράψεις όλο το ZIP ως νέο project. Κάνε replace/add μόνο τα παραπάνω αρχεία στον current unzipped φάκελο.
- Μην κρατήσεις ανοιχτό παλιό GUI process όταν ξεκινήσεις το test.

HARDWARE TEST — ΤΙ ΠΡΟΣΠΑΘΟΥΜΕ ΝΑ ΑΠΟΔΕΙΞΟΥΜΕ
1. Init και Enable χωρίς νέο regression.
2. START_TEST ACK και TEST_* events χωρίς timeout.
3. telemetry.csv περίπου 100 samples/s σε όλο το test.
4. Πλήρες plot με Iq target, Iq measured και Id, μαζί με ramp-up / hold / ramp-down.
5. pc_uno_trace.csv:
   - binary frames CRC_OK
   - μηδενικά ή ελάχιστα PC frame gaps
   - κανένα συνεχές parser/format error
6. uno_mks_trace.csv:
   - control frames sent και received να αυξάνονται σχεδόν μαζί
   - max control gap κοντά στα 10 ms
   - MKS RX/TX errors = 0
   - MKS telemetry sequence gaps ≈ 0
7. Ο κινητήρας να εκτελεί το ίδιο test profile όπως πριν, ανεξάρτητα από το GUI redraw.

ΑΝ ΤΟ TEST ΑΠΟΤΥΧΕΙ
Στείλε ολόκληρο το νέο session ZIP. Τα δύο trace CSV θα δείξουν ακριβώς σε ποιο link και σε ποιο στάδιο έγινε η απώλεια.

VALIDATION ΠΟΥ ΕΓΙΝΕ
- 73/73 automated tests PASS
- static architecture/safety checks PASS
- Python compile PASS
- UNO Q/MKS C++ host compile tests PASS
- C++ encoder -> Python decoder cross-language frame test PASS

ΔΕΝ ΕΓΙΝΕ
- Arduino IDE/CLI Verify
- πραγματικό upload
- hardware motor test

GIT COMMIT TITLE
feat: add compact binary telemetry and dual-link diagnostics
