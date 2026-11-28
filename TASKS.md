# droneforge — 100 zadataka (C i C++)

Oznake: **[C]** / **[C++]** jezik · ★ lagano · ★★ srednje · ★★★ teško.
Svaki zadatak ima **Done when** — kriterij koji pretvaraš u test (`tests/test_*.c` ili `tests/test_*.cpp`).
Preporučeni redoslijed: sekcije A → F su temelj, G–I su "pravi" sistemi, J je C++ arhitektura.
Konvencije koordinata i znakova su u `README.md` i `src/mixer.h` — drži ih se kroz sve zadatke.

---

## A. Matematika i osnove (10)

- [ ] **T001** [C] ★ — `Vec3` proširi: `v3_normalize`, `v3_lerp`, `v3_project`. *Done when:* normalizacija nulte vektora ne daje NaN, a `|normalize(v)| == 1` za 1000 nasumičnih vektora.
- [ ] **T002** [C] ★ — `wrap_pi(angle)` i `angle_diff(a,b)` (najkraća razlika kutova). *Done when:* `angle_diff(3.1, -3.1)` ≈ −0.083, a rezultat je uvijek u (−π, π].
- [ ] **T003** [C] ★★ — `Mat3` (3×3) s množenjem, transponiranjem i determinantom. *Done when:* `R * R^T == I` za rotacijske matrice (tol 1e-5).
- [ ] **T004** [C] ★★ — Rotacijska matrica iz Eulerovih kutova (ZYX) kao zasebna funkcija; zamijeni ručni račun u `sim.c`. *Done when:* svi postojeći testovi i dalje prolaze, a treći stupac matrice odgovara vektoru `up` iz `sim.c`.
- [ ] **T005** [C] ★★ — Kvaternion: množenje, konjugat, normalizacija, rotacija vektora. *Done when:* rotacija za 90° oko z preslikava (1,0,0) u (0,1,0).
- [ ] **T006** [C] ★★ — Pretvorbe Euler ↔ kvaternion ↔ matrica. *Done when:* round-trip greška < 1e-5 za 10 000 nasumičnih orijentacija (izbjegni gimbal lock ili ga testiraj posebno).
- [ ] **T007** [C] ★★ — Fiksni zarez Q15.16 (`fx_mul`, `fx_div`, `fx_sin` preko tablice). *Done when:* greška u odnosu na `float` < 0.001 u opsegu [−100, 100].
- [ ] **T008** [C] ★ — Makroi/funkcije `clamp`, `deadband`, `expo(x, k)`, `map_range`. *Done when:* testirani rubni slučajevi (`lo > hi` mora asertirati ili zamijeniti).
- [ ] **T009** [C] ★★ — CRC-8 i CRC-16/CCITT (s tablicom i bez nje). *Done when:* poznati testni vektor `"123456789"` daje 0x29B1 (CCITT-FALSE) za obje implementacije.
- [ ] **T010** [C] ★ — Biblioteka mjernih jedinica: stupnjevi↔radijani, m/s↔km/h, `g`↔m/s², mAh↔Ah. *Done when:* testovi za sve parove i za inverz.

## B. Senzori i filteri (10)

- [ ] **T011** [C] ★ — Pomični prosjek (ring buffer, O(1) po uzorku). *Done when:* rezultat jednak naivnom prosjeku zadnjih N uzoraka.
- [ ] **T012** [C] ★★ — Medijan filter (N=3, 5) za izbacivanje "spikeova" s barometra. *Done when:* pojedinačni outlier od +100 m ne prolazi na izlaz.
- [ ] **T013** [C] ★★ — Biquad filter (low-pass, high-pass) s koeficijentima iz cutoff frekvencije i Q. *Done when:* mjereno pojačanje na cutoffu ≈ −3 dB (±0.3 dB).
- [ ] **T014** [C] ★★ — Notch filter za vibracije motora (centralna frekvencija konfigurabilna). *Done when:* sinus na centralnoj frekvenciji oslabljen > 30 dB, a sinus na 1/4 te frekvencije < 1 dB.
- [ ] **T015** [C] ★★ — Kalibracija žiroskopa pri mirovanju (procjena biasa tijekom 2 s). *Done when:* u simulaciji s `gyro_bias` ≠ 0 ostatak biasa < 10 % polaznog.
- [ ] **T016** [C] ★★★ — 1D Kalmanov filter za visinu (barometar + vertikalna akceleracija). *Done when:* RMS greška manja nego kod samog barometra na istom šumnom signalu.
- [ ] **T017** [C] ★★★ — Mahony AHRS (kvaternion, PI korekcija iz akcelerometra). *Done when:* u simulaciji s linearnom akceleracijom greška nagiba manja nego kod `CompFilter`.
- [ ] **T018** [C] ★★★ — Madgwick filter (gradient descent). *Done when:* konvergira iz početne greške od 90° u < 2 s.
- [ ] **T019** [C] ★★★ — Magnetometar: kalibracija hard-iron/soft-iron (fit elipsoida ili min/max metoda) + ispravak yawa u estimatoru. *Done when:* yaw drift u `flight.csv` nestaje (|yaw| < 0.02 rad na kraju misije).
- [ ] **T020** [C] ★★ — Realističniji IMU model u simulatoru: akcelerometar osjeća linearnu akceleraciju + vibracije. *Done when:* test pokazuje da `CompFilter` tada griješi (to je motivacija za T017).

## C. Upravljanje (10)

- [ ] **T021** [C] ★★ — PID s back-calculation anti-windupom (alternativa trenutnom conditional integration). *Done when:* usporedni test: manje prekoračenje nakon dugog zasićenja.
- [ ] **T022** [C] ★★ — Feed-forward član u PID-u (`ff * setpoint_rate`). *Done when:* praćenje rampe ima manju stacionarnu grešku nego bez FF.
- [ ] **T023** [C] ★★ — Filtriran D-član (LPF na derivaciji). *Done when:* uz šum na mjerenju izlaz regulatora ima < 30 % varijance u odnosu na neflitrirani D.
- [ ] **T024** [C] ★★ — Generator trajektorije: trapezni profil brzine (ubrzanje, krstarenje, kočenje) umjesto `approach()` iz `main.c`. *Done when:* nikad ne premašuje `v_max`/`a_max`, stiže točno u cilj.
- [ ] **T025** [C] ★★★ — Minimum-jerk trajektorija između dvije točke. *Done when:* početna/završna brzina i akceleracija = 0; jerk glatka.
- [ ] **T026** [C] ★★ — "Rates" krivulje (expo + super rate, kao u Betaflightu) za RC ulaz. *Done when:* `rate(0)=0`, monotono rastuća, max = konfigurirana vrijednost.
- [ ] **T027** [C] ★★★ — Auto-tune: relay metoda → Ziegler–Nichols gainovi za rate petlju u simulatoru. *Done when:* dobiveni gainovi daju stabilan odziv (nema oscilacija nakon 2 s).
- [ ] **T028** [C] ★★ — Altitude hold iz barometra umjesto "perfektnog" `pos.z` (koristi T016). *Done when:* integracijski test lebdi unutar ±0.3 m uz šum barometra.
- [ ] **T029** [C] ★★ — Kompenzacija pada napona baterije (throttle skaliranje s `V_ref/V_bat`). *Done when:* uz napon koji pada, visina lebdenja ostaje stabilna.
- [ ] **T030** [C] ★★★ — LQR za kut+brzinu (jedna os), izračun pojačanja offline i ugradnja konstanti. *Done when:* odziv na skok kuta usporediv ili bolji od kaskadnog PID-a (mjeri settling time i overshoot).

## D. Mixer i motori (10)

- [ ] **T031** [C] ★★ — DShot150/300/600 enkoder (11-bit throttle + telemetry bit + CRC4) u 16-bitni okvir. *Done when:* poznati vektori; CRC je ispravan za sve vrijednosti 48..2047.
- [ ] **T032** [C] ★★ — PWM/OneShot125 pretvorbe (µs ↔ [0,1]). *Done when:* round-trip greška < 1 µs.
- [ ] **T033** [C] ★★ — Generički mixer s matricom `N×4` (roll, pitch, yaw, thrust po motoru) i konfiguracijama quad-X, quad-+, hex, octo. *Done when:* `mixer_quad_x` i generički mixer daju identičan izlaz za quad-X.
- [ ] **T034** [C] ★★ — Linearizacija potiska (thrust ∝ ω² → komanda ∝ √thrust). *Done when:* u simulatoru s kvadratnim modelom motora odziv na throttle je linearan (R² > 0.99).
- [ ] **T035** [C] ★★ — Nelinearni model motora u `sim.c` (potisak ∝ komanda², asimetrično ubrzanje/kočenje). *Done when:* kontroler i dalje stabilno leti (svi testovi prolaze, eventualno uz re-tuning).
- [ ] **T036** [C] ★★ — Airmode: dopusti attitude authority i pri throttle ≈ 0. *Done when:* pri throttle 0 i roll komandi motori nisu svi 0.
- [ ] **T037** [C] ★★ — Prioritet yawa: pod zasićenjem prvo žrtvuj yaw, zatim roll/pitch. *Done when:* test sa zasićenjem čuva roll/pitch razlike, a yaw smanjuje.
- [ ] **T038** [C] ★★★ — Detekcija kvara motora (jedan motor na 0) + reakcija (npr. kontrolirani pad na 3 motora, yaw se ne kontrolira). *Done when:* simulirani kvar rezultira slijetanjem bez prevrtanja (|roll|,|pitch| < 1 rad).
- [ ] **T039** [C] ★★ — Ograničenje brzine promjene motora (slew limiter). *Done when:* skok 0→1 raste najviše za `max_slew * dt` po koraku.
- [ ] **T040** [C] ★★ — Testovi i vizualizacija "mixer authority": graf koliko roll/pitch/yaw momenta je dostupno po throttleu. *Done when:* skripta `tools/mixer_authority.py` crta graf iz CSV-a koji proizvodi C program.

## E. Simulacija (10)

- [ ] **T041** [C] ★★★ — Rigid-body dinamika s kvaternionima (bez small-angle aproksimacije). *Done when:* rezultati se poklapaju s trenutnom simulacijom za male kutove, a ispravno rade i pri 90° nagiba.
- [ ] **T042** [C] ★★★ — Žiroskopski član `ω × Iω` u rotacijskoj dinamici. *Done when:* test s asimetričnim inercijama pokazuje očekivanu precesiju.
- [ ] **T043** [C] ★★ — RK4 integrator (zamjena za semi-implicitni Euler). *Done when:* na slobodnom padu s otporom greška manja od Eulera pri dt = 10 ms.
- [ ] **T044** [C] ★★ — Ground effect (povećanje potiska blizu tla) i kontakt s tlom s opruga-prigušivač modelom. *Done when:* slijetanje s 2 m/s ne "odbija" više od 5 cm.
- [ ] **T045** [C] ★★★ — Vjetar: konstantan + Dryden turbulencija (filtrirani šum). *Done when:* statistika turbulencije (varijanca) odgovara parametru ±20 %.
- [ ] **T046** [C] ★★ — Model baterije (napon pada s strujom i potrošenim mAh). *Done when:* nakon N mAh napon pada prema očekivanoj krivulji; testiran s T029.
- [ ] **T047** [C] ★★★ — Allanova varijanca iz simuliranih gyro podataka (procijeni noise i bias instability). *Done when:* procijenjeni `gyro_noise` unutar 15 % zadanog.
- [ ] **T048** [C] ★★ — Determinističko ponavljanje: isti seed → bit-identičan log. *Done when:* dva pokretanja daju identičan SHA-256 CSV-a.
- [ ] **T049** [C] ★★ — Binarni logger (fiksni zapis, header s verzijom) + čitač. *Done when:* round-trip 1 milijun zapisa bez gubitka, a datoteka je > 3× manja od CSV-a.
- [ ] **T050** [C] ★★ — Razdvoji korake: simulacija na 1 kHz, kontroler na 500 Hz, IMU na 1 kHz, GPS na 10 Hz (s kašnjenjem). *Done when:* integracijski testovi i dalje prolaze s višerazinskim taktom.

## F. Testiranje i alati (10)

- [ ] **T051** [C] ★★ — Property-based testovi: nasumični ulazi za mixer/PID/filtere (>10⁵ iteracija) uz invarijante. *Done when:* nema NaN/Inf ni izlaza van dozvoljenog raspona.
- [ ] **T052** [C] ★★ — Fuzz (libFuzzer ili AFL++) za parser iz T072. *Done when:* 10 min fuzzanja bez crasha, ASan/UBSan čisti.
- [ ] **T053** [C] ★★ — Golden-file regresija: `flight.csv` iz fiksnog seeda uspoređuje se s referentnim (uz toleranciju). *Done when:* `make regress` pada kad promijeniš gain.
- [ ] **T054** [C] ★ — Pokrivenost koda: `make coverage` (gcov/lcov). *Done when:* izvještaj prikazuje ≥ 90 % linija za `src/`.
- [ ] **T055** [C] ★★ — GitHub Actions: build + test + asan na gcc i clang. *Done when:* zelen CI na push-u.
- [ ] **T056** [C] ★ — Statička analiza: `cppcheck` i `clang-tidy` u Makefileu. *Done when:* nula upozorenja na `src/`.
- [ ] **T057** [C] ★★ — Benchmark: koliko µs traje jedan korak kontrolera (`clock_gettime`). *Done when:* ispis medijana i p99; cilj < 20 µs/korak na tvom računalu.
- [ ] **T058** [C++] ★★ — Prebaci testove na Catch2 ili GoogleTest (C kod pozivaš preko `extern "C"`). *Done when:* svi dosadašnji testovi imaju C++ ekvivalent i prolaze.
- [ ] **T059** [C] ★★★ — Mutation testing (ručno ili alatom): promijeni predznak u mixeru/PID-u i provjeri da barem jedan test padne. *Done when:* 100 % mutacija na `mixer.c` i `pid.c` je ubijeno.
- [ ] **T060** [C] ★★★ — HIL stub: kontroler komunicira sa simulatorom preko pipe-a/socketa (odvojeni procesi). *Done when:* misija iz `main.c` daje isti rezultat kao u jednom procesu.

## G. Embedded sistemski dio (10)

- [ ] **T061** [C] ★★ — Cooperative scheduler: taskovi s periodom i prioritetom (1 kHz, 500 Hz, 100 Hz, 10 Hz). *Done when:* test broji pozive po taskovima u 10 s simuliranog vremena (±1 %).
- [ ] **T062** [C] ★★ — Memory pool alokator fiksne veličine (bez `malloc` u letu). *Done when:* alokacija/oslobađanje O(1), ASan ne vidi curenja, iscrpljenje vraća `NULL`.
- [ ] **T063** [C] ★★★ — Lock-free SPSC ring buffer s `<stdatomic.h>`. *Done when:* dvije niti prebace 10⁷ poruka bez gubitka i bez ponavljanja (TSan čist).
- [ ] **T064** [C] ★★ — Konačni automat modova: DISARMED → ARMED → TAKEOFF → HOVER → MISSION → LAND → FAILSAFE. *Done when:* tablica prijelaza testirana, nedozvoljeni prijelazi odbijeni.
- [ ] **T065** [C] ★★ — Arming provjere (nagib < 10°, napon > prag, kalibracija gotova, RC link živ). *Done when:* svaki uvjet zasebno blokira arming u testu.
- [ ] **T066** [C] ★★ — Watchdog simulacija: ako petlja ne "nahrani" watchdog u 5 ms, motori idu u sigurno stanje. *Done when:* test s namjernim "zastojem" gasi motore.
- [ ] **T067** [C] ★★ — Parametri (`param_get/set`) s CRC-om i verzijom, serijalizacija u binarnu datoteku. *Done when:* oštećen bajt u datoteci se detektira, a učitavaju se default vrijednosti.
- [ ] **T068** [C] ★★ — CLI preko stdin/stdout (`set rate_roll.kp 0.06`, `get`, `save`, `arm`). *Done when:* skriptirani testovi mijenjaju gain i vide promjenu u odzivu.
- [ ] **T069** [C] ★★ — Event queue (tipizirani događaji: LOW_BATT, RC_LOST, GPS_LOST) s handlerima. *Done when:* redoslijed i prioritet događaja deterministički.
- [ ] **T070** [C] ★★★ — Statička analiza vremena izvođenja: izmjeri WCET svakog taska i dokaži da zbroj < period. *Done when:* skripta ispisuje iskorištenost CPU-a po tasku i pada ako > 70 %.

## H. Komunikacija (10)

- [ ] **T071** [C] ★★ — Vlastiti binarni protokol (MAVLink-lite): `0xFE | len | seq | msgid | payload | crc16`. *Done when:* pack/unpack round-trip za sve poruke.
- [ ] **T072** [C] ★★★ — Parser kao konačni automat (bajt po bajt) otporan na šum i resync. *Done when:* ubacivanje smeća usred toka ne ruši parser i sljedeći ispravan paket prolazi.
- [ ] **T073** [C] ★★ — Telemetrija: poruke ATTITUDE, POSITION, BATTERY, STATUS na 10–50 Hz. *Done when:* ground-station čitač rekonstruira putanju iz toka.
- [ ] **T074** [C] ★★ — UDP veza simulator ↔ ground station (`sendto`/`recvfrom`). *Done when:* gubitak 10 % paketa (ubaci namjerno) ne ruši vezu.
- [ ] **T075** [C] ★★ — Ground-station CLI koji prikazuje live status (ASCII HUD). *Done when:* prikazuje visinu, mod, bateriju i atitudu uživo.
- [ ] **T076** [C] ★★ — SBUS dekoder (25 bajtova, 16 kanala × 11 bit, failsafe flag). *Done when:* poznati vektor daje očekivane kanale.
- [ ] **T077** [C] ★★ — CRSF dekoder (CRC8 DVB-S2, tip 0x16 RC channels). *Done when:* testni okvir dekodiran ispravno, krivi CRC odbačen.
- [ ] **T078** [C] ★★ — Mapiranje RC kanala → setpointi (throttle, roll, pitch, yaw, mod switch) s deadbandom i expo. *Done when:* centar štapa daje 0 setpoint.
- [ ] **T079** [C] ★★ — Detekcija gubitka veze + failsafe (nakon 500 ms: lebdi, nakon 5 s: vrati se kući i sleti). *Done when:* simulirani prekid linka izaziva točno taj slijed.
- [ ] **T080** [C] ★★★ — Šifriranje/autentikacija paketa (HMAC-SHA256 ili ChaCha20-Poly1305 iz male biblioteke). *Done when:* izmijenjen paket se odbija, replay (isti seq) se odbija.

## I. Navigacija i autonomija (10)

- [ ] **T081** [C] ★★ — NMEA parser (`$GPGGA`, `$GPRMC`) s provjerom checksuma. *Done when:* valjani primjeri parsirani, kriv checksum odbačen.
- [ ] **T082** [C] ★★ — Pretvorba lat/lon/alt → lokalni ENU (ravninska aproksimacija i ECEF). *Done when:* udaljenost 100 m sjeverno daje y ≈ 100 m (±0.1 m).
- [ ] **T083** [C] ★★ — Izvršitelj misije: lista waypointova iz tekstualne datoteke (`x y z yaw hold`). *Done when:* `main.c` čita misiju iz datoteke umjesto ugrađenog niza.
- [ ] **T084** [C] ★★ — Geofence (cilindar + poligon): zabrani izlazak, reakcija = lebdi/RTH. *Done when:* waypoint izvan ograde je odbijen, a let prema van zaustavljen.
- [ ] **T085** [C] ★★ — Return-to-home: penjanje na sigurnu visinu, povratak, slijetanje. *Done when:* test iz 50 m udaljenosti sleti < 1 m od home točke.
- [ ] **T086** [C] ★★★ — Pure pursuit / carrot following za glatko praćenje poligonalne putanje. *Done when:* poprečna greška (cross-track) < 0.3 m na kvadratu 10×10 m.
- [ ] **T087** [C] ★★★ — Izbjegavanje prepreka metodom potencijalnih polja (kružne prepreke u 2D). *Done when:* put uspješno zaobilazi prepreku između start i cilj, bez sudara.
- [ ] **T088** [C] ★★★ — A* planiranje na 2D rešetki (occupancy grid). *Done when:* nalazi optimalan put na zadanim labirintima i javlja "nema puta" kad ga nema.
- [ ] **T089** [C] ★★★ — EKF za poziciju/brzinu (GPS 10 Hz + IMU 1 kHz, GPS šum i kašnjenje). *Done when:* RMS greška pozicije < 50 % od sirovog GPS-a.
- [ ] **T090** [C] ★★★ — Precizno slijetanje na marker: simuliraj kameru koja vraća pomak markera u pikselima, regulator ga centrira. *Done when:* slijetanje unutar 10 cm od markera u 20 od 20 pokušaja (različiti seedovi).

## J. C++ arhitektura (10)

- [ ] **T091** [C++] ★★ — RAII omotač oko C biblioteke (`class Sim`, `class Controller`) bez kopiranja C koda. *Done when:* ASan čist, nema ručnih `free`/`reset` u korisničkom kodu.
- [ ] **T092** [C++] ★★ — `template <size_t N> struct Vec` i `Matrix<R,C>` s `constexpr` operacijama. *Done when:* `static_assert` provjere na compile-timeu (npr. `Matrix<3,3>::identity() * v == v`).
- [ ] **T093** [C++] ★★ — Jake jedinice (strong types): `Meters`, `Radians`, `Seconds`, `MetersPerSecond`. *Done when:* `Meters + Seconds` se ne kompajlira (test preko `static_assert(!std::is_invocable_v<...>)`).
- [ ] **T094** [C++] ★★ — Automat modova s `std::variant` + `std::visit` umjesto `switch`. *Done when:* ponašanje identično C verziji iz T064 (isti test-vektori).
- [ ] **T095** [C++] ★★★ — Sučelja kao koncepti (C++20): `Estimator`, `Controller`, `MotorModel` — zamjenjive implementacije. *Done when:* ista misija radi s `CompFilter` i s Mahonyjem bez izmjene kontrolera.
- [ ] **T096** [C++] ★★★ — EKF s Eigenom (matrice stanja, Jacobijani), usporedi s tvojim C EKF-om iz T089. *Done when:* rezultati se poklapaju do 1e-4 na istim podacima.
- [ ] **T097** [C++] ★★★ — Višenitna simulacija: simulator, kontroler i logger u zasebnim `std::jthread`ovima s SPSC redom. *Done when:* TSan čist; izlaz jednak jednonitnoj verziji.
- [ ] **T098** [C++] ★★ — Python bindings (pybind11) za `Sim` i `Controller` + test u `pytest`. *Done when:* iz Pythona pokreneš misiju i crtaš rezultat bez CSV-a.
- [ ] **T099** [C++] ★★ — Benchmark C vs C++ (Google Benchmark): isti korak kontrolera, mjeri overhead apstrakcija. *Done when:* razlika dokumentirana; cilj < 5 % overheada uz `-O2`.
- [ ] **T100** [C++] ★★★ — Plugin arhitektura: kontroler kao dinamička biblioteka (`dlopen`) s C ABI-jem i C++ omotačem. *Done when:* mijenjaš gainove/algoritam bez ponovnog kompajliranja glavnog programa.

---

### Prijedlog redoslijeda za prvih 2 tjedna
1. **T001–T004, T008, T011, T013, T021–T024** — nadogradnja matematike i regulatora na postojećem kodu.
2. **T041, T043, T048, T053** — realističniji simulator + deterministična regresija.
3. **T061, T064, T065, T071, T072** — sistemski dio: scheduler, modovi, protokol.
4. **T091–T095** — prvi C++ sloj nad onim što već radi.
