# droneforge

Mali flight-control stack u C-u za učenje: PID, filteri, mixer za kvadkopter, simulator fizike i testovi.
Sve se vrti na računalu (bez hardvera), a regulatori su napisani tako da se kasnije mogu prebaciti na mikrokontroler.

## Brzi start
```bash
make test        # svi unit i integracijski testovi
make asan        # isto, uz AddressSanitizer + UBSan
make run         # simulira misiju i piše flight.csv
python3 tools/plot.py flight.csv   # (treba matplotlib) -> flight.png
```

Primjer izlaza (`make run` + `tools/plot.py`):

![Demo misija](docs/flight.png)

## Struktura
| Datoteka | Šta radi |
|---|---|
| `src/vec3.h` | Vektor 3D, `clampf`, konstante |
| `src/pid.[ch]` | PID: D na mjerenju, conditional-integration anti-windup |
| `src/filter.[ch]` | LPF 1. reda, komplementarni filter, akcelerometar → roll/pitch |
| `src/mixer.[ch]` | Quad-X mixer sa zasićenjem (prvo smanji authority, onda pomakni) |
| `src/sim.[ch]` | Fizika kvadkoptera (potisak, momenti, lag motora, otpor, vjetar) + šumni IMU |
| `src/ctrl.[ch]` | Estimator + kaskada: pozicija → brzina → nagib → kut → brzina rotacije → mixer |
| `src/main.c` | Demo misija (polijetanje, kvadrat, okret, slijetanje), CSV na stdout |
| `tests/` | `minitest.h` + testovi po modulu; `test_sim.c` ima zatvorenu petlju (hover, waypoint, vjetar, yaw, slijetanje) |
| `tools/plot.py` | Graf iz `flight.csv` (pozicija, atituda, motori) |
| `docs/flight.png` | Primjer grafa demo misije |
| `TASKS.md` | **100 zadataka** za C i C++ (svaki je i GitHub issue) |

## Konvencije (bitno za sve zadatke)
- Svijet: x, y horizontalno, **z gore**. Tijelo: **x naprijed, y lijevo, z gore**.
- Roll oko x: pozitivan = desna strana dolje → leti desno. Pitch oko y: pozitivan = nos dolje → leti naprijed. Yaw oko z.
- Motori (pogled odozgo): M0 prednji desni, M1 stražnji desni, M2 stražnji lijevi, M3 prednji lijevi.
- Jedinice: SI (m, s, rad, N, kg). Komande motora su normalizirane [0,1].

## Poznata ograničenja (namjerna — to su zadaci)
- Yaw se procjenjuje samo integracijom žiroskopa, pa polako "pliva" zbog biasa (nema magnetometra) → T019.
- Akcelerometar u simulatoru mjeri samo smjer gravitacije, bez linearne akceleracije → T020, T017.
- Aproksimacija malih kutova i bez žiroskopskog člana → T041, T042.
- Pozicija/brzina su "savršen GPS" → T089.

## Rad na zadacima
- Svaki zadatak iz `TASKS.md` je GitHub issue s istim brojem: **T001 = #1, …, T100 = #100**.
  Labele: jezik (`lang:C`, `lang:C++`), težina (`★ lagano`, `★★ srednje`, `★★★ teško`), `start-here` (plan za prva 2 tjedna), sekcija (`A-matematika` … `J-cpp`); milestone = sekcija.
- Jedan zadatak = jedna grana, npr. `t013-biquad`, i jedan PR s `Closes #13` u opisu.
- Kriterij *Done when* iz issuea pretvori u test u `tests/` prije nego zatvoriš issue.
- Prije PR-a: `make test` i `make asan` moraju proći.
