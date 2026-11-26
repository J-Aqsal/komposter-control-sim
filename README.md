# Simulasi Kontrol Komposter Drum (Hot-Rot)

> **Status: sandbox internal untuk menguji rumus.**
> Program ini bukan produk jadi. Fungsinya cuma mengetes model plant dan metode kontrol di Python. Kalau rumusnya sudah terbukti oke, baru dipindah ke simulasi lanjutan (mis. Proteus/Wokwi) atau ke firmware mesin aslinya.

## Ini simulasi untuk apa?

Kita akan membuat **mesin komposter hot-rot**. Di dalam **drum utamanya** ada tiga hal yang harus dijaga supaya kompos matang dengan baik:

| Variabel | Aktuator | Arah error | Default (awal → target) |
|----------|----------|------------|--------------------------|
| Suhu (°C) | Heater | direct: $e = SP - PV$ | 50 → 55 |
| O₂ (%) | Blower | direct: $e = SP - PV$ | 12 → 18 |
| CO₂ (%) | Exhaust fan | reverse: $e = PV - SP$ | 8 → 2 |

Simulasi ini membandingkan **tiga metode kontrol** untuk tiap variabel, lalu menyimpulkan metode mana yang paling bagus:

- **PID-ZN**: PID dengan tuning Ziegler–Nichols
- **PID-TL**: PID dengan tuning Tyreus–Luyben
- **Fuzzy**: Fuzzy Sugeno orde-0

Semua spesifikasi fisik (ukuran drum, daya heater, aliran blower/fan, dst.) dan setpoint bisa diubah lewat `config.json`, jadi tidak ada angka yang di-hardcode.

## Dokumen terkait

- Presentasi (Canva): <https://canva.link/dv5m7hlffqfl8lu> (juga ada `Sistem_Kontrol_Komposter.pptx` di repo ini)
- Penjelasan lengkap (Notion): <https://app.notion.com/p/Smart-Composter-4121a8be5850806e9d2ffe3398390b3b?source=copy_link>
- Spesifikasi rumus asli: [`AGENT.md`](AGENT.md). Bagian Neural Network di dalamnya **tidak dipakai**.

## Video

<!-- SLOT VIDEO: ganti baris di bawah ini dengan URL hasil upload (lihat cara di bagian bawah chat/README maintainer). -->
<!-- https://github.com/user-attachments/assets/ISI-DI-SINI -->

_Video belum ditambahkan._

---

## Cara pakai

Butuh Python 3 dengan `numpy` dan `matplotlib` (`pytest` kalau mau menjalankan tes).

```bash
pip install numpy matplotlib pytest

python main.py                                 # pakai config.json, hasil ke output/
python main.py --config lain.json --out hasil2 # config dan folder output sendiri
python -m pytest tests                         # jalankan tes
```

Mengubah simulasi = **edit `config.json`, jalankan ulang**. Auto-tune PID dan tuning Fuzzy dihitung ulang otomatis.

Struktur kode:

| File | Isi |
|------|-----|
| `config.json` | semua spesifikasi fisik, setpoint, kondisi awal, `dt`, durasi |
| `plant.py` | model fisik drum (suhu, O₂, CO₂) |
| `controllers.py` | PID, Fuzzy, relay auto-tune, rumus tuning ZN/TL |
| `main.py` | loop simulasi, metrik, grafik, kesimpulan |
| `tests/test_sim.py` | tes |

### Alur program

Untuk **setiap variabel**:

1. Baca `config.json`.
2. **Relay auto-tune**: plant diberi relay sampai berosilasi, lalu didapat $K_u$ dan $P_u$.
3. Hitung gain PID (ZN dan TL) dari $K_u$, $P_u$.
4. Tuning Fuzzy: cari skala keluaran $g$ dengan IAE terkecil.
5. Simulasikan tiap metode: `sensor → error → kontroler → aktuator → plant → PV baru`.
6. Hitung metrik, simpan CSV, gambar grafik.
7. Buat kesimpulan berdasarkan peringkat metrik.

---

## Rumus yang dipakai

Notasi: $PV$ = nilai terukur, $SP$ = setpoint, $\Delta t$ = langkah waktu, $u$ = keluaran kontroler (0–100 %).

### 1. Aktuator ON/OFF

Aktuator mati kalau $u <$ `threshold` (default 0,5 %). Kalau nyala, $r = u/100$.

$$Q_h = r \cdot P_{max} \cdot \eta \qquad F_b = r \cdot F_{b,max} \qquad F_e = r \cdot F_{e,max}$$

### 2. Model plant (`plant.py`)

Dihitung per step dengan **solusi eksak (closed-form)**, jadi stabil berapa pun $\Delta t$.

**Suhu.** Konstanta waktu termal dan suhu steady-state:

$$\tau = \frac{m \cdot c_p}{U \cdot A} \qquad T_{ss} = T_{amb} + \frac{Q_h + Q_b}{U \cdot A}$$

$$T_{k+1} = T_{ss} + (T_k - T_{ss}) \, e^{-\Delta t / \tau}$$

Heater mati berarti $Q_h = 0$.

**O₂.**

- Blower mati (O₂ hanya dikonsumsi kompos):

$$C_{k+1} = \max(C_k - R_{o2} \cdot \Delta t,\; 0)$$

- Blower nyala (udara segar masuk):

$$\tau_b = \frac{V}{F_b} \qquad C^* = C_{in} - \tau_b \cdot R_{o2}$$

$$C_{k+1} = \max\left(C^* + (C_k - C^*) \, e^{-\Delta t / \tau_b},\; 0\right)$$

**CO₂.**

- Fan mati (CO₂ naik karena produksi kompos):

$$C_{k+1} = C_k + R_{co2} \cdot \Delta t$$

- Fan nyala (CO₂ dibuang):

$$C^* = C_{in} + \frac{V \cdot R_{co2}}{F_e}$$

$$C_{k+1} = \max\left(C^* + (C_k - C^*) \, e^{-F_e \Delta t / V},\; 0\right)$$

### 3. PID diskrit (`controllers.PID`)

$$D = \frac{e_k - e_{k-1}}{\Delta t} \qquad I \leftarrow I + e_k \Delta t$$

$$u = \mathrm{clip}\left(K_p e_k + K_i I + K_d D,\; 0,\; 100\right)$$

**Anti-windup:** integral $I$ tidak diperbarui kalau $u_{mentah} > 100$ dan $e > 0$, atau $u_{mentah} < 0$ dan $e < 0$.

### 4. Relay auto-tune (Åström–Hägglund)

Plant orde-1 tidak berosilasi dengan P-only, jadi $K_u$ dan $P_u$ dicari lewat relay: $u = 50 \pm d$ dengan histeresis $\varepsilon$ = `hyst_frac` × (jarak awal ke SP).

$$K_u = \frac{4d}{\pi a} \qquad P_u = \text{periode rata-rata osilasi PV}$$

dengan $a$ = amplitudo osilasi PV.

### 5. Tuning PID

| Metode | $K_p$ | $T_i$ | $T_d$ |
|--------|-------|-------|-------|
| Ziegler–Nichols | $0{,}6\,K_u$ | $P_u/2$ | $P_u/8$ |
| Tyreus–Luyben | $K_u/2{,}2$ | $2{,}2\,P_u$ | $P_u/6{,}3$ |

$$K_i = \frac{K_p}{T_i} \qquad K_d = K_p \cdot T_d$$

### 6. Fuzzy Sugeno orde-0 (`controllers.Fuzzy`)

**Normalisasi input** (supaya rule base sama untuk semua variabel), dengan $span = |SP - PV_{awal}|$:

$$E_n = \mathrm{clip}\left(\frac{e}{span},\,-1,\,1\right) \qquad dE_n = \mathrm{clip}\left(\frac{\dot e \cdot P_u}{span},\,-1,\,1\right)$$

**Himpunan** (fungsi keanggotaan segitiga):

- Error $E$: NB, NS, ZE, PS, PB (pusat −1; −0,5; 0; 0,5; 1)
- Delta error $dE$: N, Z, P (pusat −1; 0; 1)

**15 aturan** (gaya PI-inkremental, error positif besar berarti naikkan $u$):

$$C_{ij} = \mathrm{clip}\left(E_i + 0{,}5 \, dE_j,\; -1,\; 1\right)$$

**Inferensi** (t-norm product) dan keluaran:

$$w_{ij} = \mu_{E_i}(E_n) \cdot \mu_{dE_j}(dE_n) \qquad \Delta u = \frac{\sum w_{ij} C_{ij}}{\sum w_{ij}}$$

$$u_k = \mathrm{clip}\left(u_{k-1} + g \cdot \Delta u \cdot \frac{100}{P_u} \cdot \Delta t,\; 0,\; 100\right)$$

**Tuning:** satu-satunya parameter bebas adalah skala keluaran $g$, dipilih dari {0,25; 0,5; 1; 2; 4; 8; 16; 32} yang **IAE-nya terkecil** (grid search). Karena $u$ mengintegrasikan $\Delta u$, error steady-state menuju 0.

### 7. Metrik

Progres menuju setpoint (0 = awal, 1 = di SP):

$$p = \frac{PV - PV_{awal}}{SP - PV_{awal}}$$

| Metrik | Definisi |
|--------|----------|
| Response time | waktu pertama $p \ge 63{,}2\%$ |
| Rise time | waktu $p$ naik dari 10 % ke 90 % |
| Peak time | waktu $p$ maksimum |
| Overshoot | $\max(0,\; p_{max} - 1) \times 100\%$ |
| Settling time | waktu terakhir PV keluar dari band $\pm 2\%$ SP (`n/a` kalau sampai akhir belum masuk band) |
| Steady-state error | nilai absolut rata-rata $e$ pada 10 % data terakhir |

$$\mathrm{IAE} = \sum_k \lvert e_k \rvert \, \Delta t \qquad \mathrm{ISE} = \sum_k e_k^2 \, \Delta t$$

### 8. Kesimpulan (metode terbaik)

Per variabel, tiap metode diberi peringkat (0 = terbaik) pada **IAE, settling time, overshoot, steady-state error**. Peringkat dijumlahkan, jumlah terkecil = terbaik. Settling `n/a` dihitung paling buruk. Hasilnya dihitung dari data, bukan teks tetap.

---

## Hasil

Semua hasil ada di folder `output/`:

| File | Isi |
|------|-----|
| `{PID-ZN,PID-TL,Fuzzy}_{temp,o2,co2}.csv` | data per detik: `t, sp, pv, error, u, actuator_on, actuator_value` |
| `metrics.csv` | semua metrik per variabel per metode |
| `temp_response.png`, `o2_response.png`, `co2_response.png` | tiap gambar berisi grafik PV (3 metode jadi satu), grafik error (3 metode jadi satu), dan tabel metrik |
| `kesimpulan.txt` | metode terbaik per variabel plus gain hasil tuning |

Cara membaca grafik: garis putus-putus hitam = setpoint, area abu-abu = band ±2 % (di dalam band berarti sudah *settle*). Di grafik error, makin dekat ke 0 makin bagus.

### Contoh hasil (config default)

| Variabel | Terbaik | IAE | Settling | Overshoot | Urutan |
|----------|---------|-----|----------|-----------|--------|
| Suhu | **PID-ZN** | 3264,6 | 1018 s | 2,3 % | PID-ZN > Fuzzy > PID-TL |
| O₂ | **Fuzzy** | 511,3 | 226 s | 0 % | Fuzzy > PID-ZN > PID-TL |
| CO₂ | **PID-ZN** | 457,5 | 651 s | 4,1 % | PID-ZN > Fuzzy > PID-TL |

Catatan cara membaca:

- Urutan murni dari **jumlah peringkat**, besar selisihnya tidak dihitung. Selisih sangat tipis (mis. IAE 3265 vs 3272 di suhu) tetap menghasilkan peringkat berbeda. Lihat `metrics.csv` untuk angka sebenarnya.
- PID-ZN agresif (respons cepat, overshoot kecil tapi ada). Fuzzy tidak overshoot tapi lebih lambat di CO₂. PID-TL paling hati-hati dan konvergen paling lambat. Di CO₂, settling-nya `n/a` karena band ±2 % dari SP 2 % sangat sempit.
- Hasil **bergantung config**. Ganti ukuran drum, daya heater, setpoint, atau `hyst_frac`, dan juaranya bisa berubah.
- Belum dinilai: seberapa sering aktuator hidup-mati dan seberapa agresif $u$ berubah.

---

## `config.json`

### `drum` dan `thermal`

| Parameter | Satuan | Arti |
|-----------|--------|------|
| `V` | m³ | volume rongga udara (makin besar, O₂/CO₂ makin lambat berubah) |
| `A` | m² | luas permukaan dinding (kehilangan panas $U \cdot A$) |
| `m` | kg | massa kompos |
| `cp` | J/(kg·K) | kapasitas panas spesifik kompos |
| `U` | W/(m²·K) | koefisien perpindahan panas dinding |
| `Tamb` | °C | suhu lingkungan |
| `Qb` | W | kalor biologis dari aktivitas mikroba |

### Aktuator dan gas

| Bagian | Parameter | Arti |
|--------|-----------|------|
| `heater` | `P_max` (W), `eff` (0–1), `threshold` (%) | daya maksimum, efisiensi, batas ON |
| `blower` | `Fb_max` (m³/s), `Cin` (% O₂ udara masuk), `threshold` | aliran maksimum, kadar O₂ udara segar (≈21) |
| `fan` | `Fe_max` (m³/s), `Cin` (% CO₂ udara pengganti), `threshold` | aliran maksimum, kadar CO₂ udara segar (≈0,04) |
| `gas` | `Ro2`, `Rco2` (%/s) | laju konsumsi O₂ dan produksi CO₂ oleh kompos |

### `relay` dan `variables`

| Parameter | Arti |
|-----------|------|
| `relay.d` | amplitudo relay ($u = 50 \pm d$, maks 50) |
| `relay.hyst_frac` | lebar histeresis sebagai pecahan dari jarak awal ke SP. Makin kecil, PID makin agresif |
| `variables.{temp,o2,co2}.sp` | setpoint |
| `variables.{temp,o2,co2}.init` | nilai awal |
| `variables.{temp,o2,co2}.dt` | langkah waktu (detik) |
| `variables.{temp,o2,co2}.duration` | lama simulasi (detik) |

### Batas setpoint (cek sebelum mengubah config)

Setpoint hanya tercapai kalau ada dalam jangkauan aktuator pada daya penuh:

- **Suhu:** $SP < T_{amb} + \dfrac{P_{max}\,\eta + Q_b}{U \cdot A}$. Tanpa pendingin, suhu juga tidak bisa turun di bawah $T_{amb} + \dfrac{Q_b}{U \cdot A}$.
- **O₂:** $SP < C_{in} - \dfrac{V}{F_{b,max}} R_{o2}$ (itu sebabnya default SP O₂ = 18, bukan 21).
- **CO₂:** $SP > C_{in} + \dfrac{V \cdot R_{co2}}{F_{e,max}}$.

Program belum memperingatkan setpoint di luar jangkauan. Akibatnya hasil tidak konvergen dan relay auto-tune bisa gagal ("limit cycle tidak terbentuk").
