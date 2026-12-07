# NOVA mini – kĺb ramena pre ruku N4: K0 vs J1a vs J1b (v6)

Stav 7. 12. 2026. Nadväzuje na v5 (`NAVRH_ruky.md`, `zdroj/v5_ruky_klby`). Ruka je **N4** (18,6 × 27,2 mm), pohon **C2**.
Súradnice: mm, Z hore, predok −Y, ľavá strana robota +X, os ramena ∥ X cez (y 3, z −17). Čísla platia pre ľavú stranu;
pravá je zrkadlová. Je to stále koncept, nie model na tlač.

## 1. Zhrnutie

| | **K0 – dnešný krúžok** | **J1a – valec Ø21,2** | **J1b – valec Ø22,8** |
|---|---|---|---|
| na pohľad | tenký čierny krúžok Ø13,4 v medzere | čierny valec s drážkou | výraznejší valec ako na R01 |
| ruka von oproti dnešku | 0 | **+0,8 mm** | **+2,5 mm** |
| šírka robota (podstavec 146) | 147,0 mm | 148,6 mm | 152,0 mm |
| biela ruka ↔ trup v pokoji | 3,87 | 4,65 | 6,29 |
| najmenšia medzera ruky −45…+130° | 1,72 | 2,18 | 3,20 |
| najmenšia medzera ruky po dorazy −51…+135,5° | 1,62 | 2,18 | 3,20 |
| skrutka-hriadeľ | DIN 6912 M4×16 8.8 | DIN 6912 M4×16 8.8 | ISO 14580 M4×20 A2-70 (TX20) |
| skladom | LaskaKit, 2910 ks | LaskaKit, 2910 ks | 3DJake / CNC Kitchen, 28 ks (25. 11.) |
| otvorený bod | krúžok ↔ otvor ruky len 0,3 mm | – | dlhšia nerezová skrutka, kľúč TX20 |

Požiadavky: biela ruka ↔ trup / zátka ≥ 1,0 mm; točiaci sa diel ↔ pevný, viditeľná škára ≥ 0,8 mm; skrytá ≥ 0,3 mm.
**Všetky tri verzie ich spĺňajú v celom rozsahu pohybu, okrem jedného bodu pri K0** (pozri bod 4).

Prečo nie pôvodný J1: valec Ø26,8 je na ruku širokú 27,2 mm priveľký (čierny kruh by zabral celú šírku ruky
a nezostal by biely lem). Ruka by musela ísť von o 3 mm a robot by mal asi 153 mm.

## 2. Ako je J1 poskladaný (J1a aj J1b)

Dva čierne diely s rovnakým priemerom. Spolu pôsobia ako jeden valec s drážkou (ako R01 / R08).

* **05 – pevný krúžok na zátke.**
  * Je to samostatný výtlačok, čierny. Pri J1a má Ø21,2, pri J1b Ø22,8.
  * Nasunie sa natesno na krúžok zátky C2 (r 6,7) **až po dotiahnutí 3 skrutiek zátky** (M2, r 9, az 90/210/330).
    Skrutky potom zakrýva.
  * Spodok kopíruje šikmé čelo zátky, takže sa krúžok sám nepretočí. Vrch je ploché čelo so skosením
    (J1a x 48,0, J1b x 49,0).
  * Hrúbka je 1,2–4,9 mm (J1a), resp. 1,3–6,1 mm (J1b).
  * Pri servise sa po zložení ruky stiahne prstami.
  * **J1a:** čelo zátky sa pod krúžkom zrovná na x 46,8 (dole uberie najviac 0,9 mm), aby mal krúžok všade aspoň 1,2 mm.
  * *Prečo nie jeden diel so zátkou:* hlava skrutky M2 pri r 9 potrebuje prístupový otvor Ø4,2. Pri valci r 10,6 by ten
    otvor prerazil bok valca.
* **04 – kryt kĺbu na ruke (točí sa s rukou).**
  * Je to čierna rúra r 7,6 … r04 (J1a r 10,6, J1b r 11,4). Ide od škáry 0,8 za krúžkom 05 až po x 56,3 / 58,4.
  * Je to jeden výtlačok s nábojom ruky C2.
  * Ruka má v stene otvor r04 + 0,15 a kryt je do neho vlepený.
  * Na prednom konci má zúžený lem, ktorý tvorí drážku medzi 04 a 05.
* **Pohon C2 sa nemení.** Celý stoh sa len posunie s rukou, o 0,18 (potreba N4) + posun ruky. Vo všetkých troch verziách je
  preto rovnako ďaleko od stien ruky: stena 3,5 mm, rezerva +2,0 (`fit_c.py`, `out/fitc_N4_*.json`).

## 3. Skrutka-hriadeľ

Hrot skrutky musí zakryť celý otvor kolieska 18 z (x 41,84–44,24), takže hrot ≤ 41,5. Zároveň musí ostať ≥ 0,5 mm
pred čelom nálitku stĺpa (x 38,4), takže hrot ≥ 38,9.

* **K0:** hrot x 40,68 – OK.
* **J1a:** M4×16 stačí. Ruka ide von len o 0,8, hrot je na x 41,48 – OK, tesne pod hranicou 41,5. Preto J1a nemôže ísť von
  viac ako o 0,8 mm.
* **J1b:** s M4×16 by bol hrot na x 43,18 a koliesko by viselo na hladkej časti. Treba **M4×20**: hrot x 39,18,
  0,78 mm pred nálitkom – OK.
  * Skladom je ISO 14580 M4×20 A2-70 s nízkou valcovou hlavou Ø7 × 3,1 a Torx TX20 (3DJake / CNC Kitchen, 28 ks pri
    kontrole 25. 11.).
  * Polguľatá hlava (ISO 7380) nejde, lebo hlava skrutky je zároveň čap v ložisku.
  * Unášač dostane namiesto šesťhranu 3 tlačený kľúč TX20.
  * Nerez A2-70 je slabší ako 8.8 (medza klzu ≈ 450 vs 640 MPa). V pevnostnom
    prepočte stĺpa (otvorený bod z v2b) sa má počítať s A2-70.
  * Pred objednaním ešte raz overiť sklad.

## 4. Nezávislá kontrola (`zdroj/v6_n4_klb/chk6.py` → `out/chk6.json`)

Kontrola beží na skutočných sieťach trupu, zátky a jej skrutiek (GLB z 27. 11.), na ruke N4 zo zdrojového modelu
a na pohone C2. Ruka sa otáča po 1° od dorazu −51° po doraz +135,5°.

* **Čierny diel naozaj sedí v ruke.**
  * K0: náboj C2 je vnútri ruky, stena 3,5 mm.
  * J1a: kryt 04 prechádza stenou ruky (1,6 mm) po celom obvode, za stenu presahuje aspoň 1,2 mm.
    Od švu ruky je ≥ 1,45 mm, biely lem okolo otvoru je ≥ 2,8 mm. Z ruky vyčnieva 1,2 (hore) až 4,7 mm.
  * J1b: presah aspoň 0,94, od švu ≥ 0,88, biely lem ≥ 2,0, vyčnieva 2,3–6,1 mm.
* **Medzery počas pohybu:** pozri tabuľku v bode 1 a graf na `obrazky/v6_overenie_vole.png`.
  * Pri J1 je medzera ruky k zátke / 05 rovnaká pri každom uhle. Krúžok 05 je totiž rotačný okolo osi.
  * Pri K0 sa medzera zmenšuje smerom k +135° (1,62 mm na doraze).
* **Pevné vôle J1** (nezávisia od uhla):
  * 04 ↔ 05: 0,8
  * 04 ↔ krúžok zátky / doraz C2: 0,9
  * 04 ↔ unášač: 4,3 (J1a) / 3,9 (J1b)
  * 04 ↔ zátka: 1,1
  * 04 ↔ skrutky zátky: 2,4 / 3,4
  * 04 ↔ magnetové stĺpiky krytu ruky: 3,9 / 3,2
* **K0 – otvorený bod:** krúžok zátky r 6,7 vchádza do otvoru ruky r 7,0, takže škára je len **0,3 mm**. Krúžok stojí,
  ruka sa točí a škára je vidieť v medzere medzi rukou a trupom. Pravidlo pre viditeľnú škáru je 0,8 mm, preto by pri K0
  mal byť otvor ruky Ø15 (r 7,5). Pohon C2 to dovolí, ale nie je to ešte prepočítané. Pri J1 je táto škára skrytá
  v kryte 04 (0,9).

## 5. Obrázky a 3D

* `obrazky/v6_detail_ramena_K0_J1a_J1b.png` – detail ramena: spredu, šikmo, zboku, zozadu, ruka zdvihnutá o 90°, rez.
* `obrazky/v6_robot_K0.png`, `v6_robot_J1a.png`, `v6_robot_J1b.png` – celý robot: veľký záber ako R01, spredu, zozadu,
  z oboch bokov, zhora a šikmo z troch strán.
* `obrazky/v6_overenie_vole.png` – graf medzier podľa uhla ruky a tabuľka všetkých kontrol.
* `obrazky/v6_samostatne/<K0|J1a|J1b>/` – každý pohľad ako samostatný obrázok.
* `model_3d/v6_n4_klb/` – GLB každej verzie (v zipe), návod je v `CITAJ_MA.txt`.

Zdroj: `zdroj/v6_n4_klb/`
* `klb6.py` – geometria
* `n4lib.py` – scéna
* `chk6.py` – kontrola
* `chart6.py` – graf
* `scene6.py` – rendery
* `sheet6.py` – hárky
* `export_glb6.py` – GLB

## 6. Odporúčanie

* **J1a**, ak má robot zostať úzky. Dá ten istý čierny valec ako na R01, len tenší. Robot je širší len o 1,6 mm,
  skrutka ostáva rovnaká a všetky vôle sú väčšie ako pri K0.
* **J1b**, ak je hlavné, aby to vyzeralo ako R01. Valec je výraznejší, ale robot je o 5 mm širší (152 mm, podstavec 146)
  a treba dlhšiu nerezovú skrutku.
* **K0** len vtedy, ak sa otvor ruky zväčší na Ø15.
