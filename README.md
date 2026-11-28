# DSP Reflex Game

Embedded sustav za mjerenje vremena reakcije korisnika na zvučni signal (pljesak) s ugrađenom digitalnom obradom signala (DSP) u stvarnom vremenu. Projekt je razvijen za mikrokontroler **ESP32-C3**.

## Pregled sustava

Uređaj mjeri vrijeme proteklo od generiranja zvučnog signala do detekcije korisnikovog pljeska. Kako bi se spriječilo lažno aktiviranje (govor, šum iz okoline ili varanje), sustav koristi vlastitu implementaciju **Brze Fourierove transformacije (FFT)** i analizu energije signala u stvarnom vremenu prije potvrde ispravnosti reakcije.

### Ključne značajke

* **Automatska kalibracija šuma:** Na početku svake runde mjeri pozadinski šum tijekom 1 sekunde i određuje dinamički prag osjetljivosti pomoću medijana.
* **Kružni spremnik (Ring Buffer):** Kontinuirano snima 2048 uzoraka pri 8000 Hz kako bi se uhvatio cijeli impuls pljeska prije i nakon detekcije.
* **FFT analiza u stvarnom vremenu:** Obrada okvira od 512 uzoraka (uz 50% preklapanja) s Hammingovom prozorskom funkcijom i predizračunatim *twiddle* faktorima.
* **Klasifikacija zvuka:** Ekstrakcija 8 vremenskih i spektralnih značajki (ZCR, energija, spektralni centroid i varijanca) te binarna klasifikacija (Pljesak / Nije pljesak) temeljena na energiji signala (`EM_THRESHOLD = 0.13`).
* **Zaštita od varanja:** Detektira preuranjene reakcije prije zvučnog signala te reakcije brže od 100 ms (`CHEAT_GUARD_MS`).
* **Ljestvica najboljih (Leaderboard):** Pamti i prikazuje top 3 najbrža vremena reakcije.

## Korišteni hardver

* **Mikrokontroler:** ESP32-C3 Mini (RISC-V, 160 MHz)
* **Mikrofon:** Elektret mikrofonska kapsula CZN15E (spojena izravno na analogni ADC ulaz, uz 4x *oversampling*)
* **Zaslon:** LCD 16x2 s I2C sučeljem (adresa `0x27`)
* **Zvučnik:** Piezo buzzer

## Spajanje pinova

| Komponenta | Pin na ESP32-C3 | Napomena |
| :--- | :--- | :--- |
| Mikrofon (`MIC_PIN`) | GPIO 1 | Analogni ulaz (ADC) |
| Piezo buzzer (`BUZZER_PIN`) | GPIO 4 | Digitalni izlaz |
| LCD 16x2 (I2C) | SDA / SCL | Prema I2C pinovima pločice |

## Struktura repozitorija

* `DSP_Reflex_Game.ino` – Glavni programski kod (stroj stanja igre, akvizicija zvuka, klase `Complex`, `FFT`, `Processing` i `NewSample`).
* `ModelData.h` – Zaglavlje s predizračunatim koeficijentima za Hammingov prozor (`hamming_coeff`), *twiddle* faktorima (`twiddle_real`, `twiddle_imag`) te pragom odluke (`EM_THRESHOLD`).

## Kako pokrenuti projekt

1. Instalirajte **Arduino IDE** i dodajte podršku za **ESP32** mikrokontrolere.
2. Putem *Library Managera* instalirajte biblioteku **`LiquidCrystal_I2C`**.
3. Preuzmite obje datoteke (`DSP_Reflex_Game.ino` i `ModelData.h`) i smjestite ih u istu mapu naziva `DSP_Reflex_Game`.
4. Spojite komponente prema tablici iznad.
5. Otvorite `DSP_Reflex_Game.ino`, odaberite odgovarajući **ESP32-C3** port i prenesite kod na pločicu (brzina serijske komunikacije: `115200 baud`).

## Eksperimentalni rezultati

Model je treniran i validiran na 127 snimljenih uzoraka (pljesak, govor, zvižduk) prikupljenih izravno putem ugrađene mikrofonske kapsule. Zbog korištenja nepojačanog mikrofona, statistička analiza (LDA i *leave-one-out* unakrsna validacija) pokazala je da je **energija signala** najstabilnija značajka za odvajanje pljeska od govora i zvižduka, postižući točnost od **80,4%** na testnom skupu.

## Autori

Projekt je izrađen u sklopu kolegija **Sustavi za digitalnu obradu signala** na Fakultetu elektrotehnike, strojarstva i brodogradnje (FESB) u Splitu:
* Ina Čamber
* Ivana Ereš
* Ariana Zovko
