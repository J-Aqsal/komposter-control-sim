# AGENT.md — Simulasi Komposter Drum (Suhu, O2, CO2) — Dinamis + Metrik

Program ini mensimulasikan drum kompos untuk menjaga kadar suhu, O2, dan CO2.
Metode kontrol: PID vs Fuzzy vs Neural Network. Output kontrol menentukan kapan
aktuator menyala: heater (suhu), blower (O2), exhaust fan (CO2).

File utama: `main.py`. Output: folder `output/`.

---

## 1. Rumus Matematis (LaTeX)

### 1.1 Model Plant (di `plant.py`)

**Konstanta waktu termal:**
```latex
\tau = \frac{m \cdot c_p}{U \cdot A}
```

**Heater NYALA (upTemp):**
```latex
T(t) = T_{inf} + \frac{Q_h + Q_b}{U \cdot A}
       + \left(T_0 - T_{inf} - \frac{Q_h + Q_b}{U \cdot A}\right) e^{-t / \tau}
```

**Heater MATI (downTemp):**
```latex
T(t) = T_{inf} + \frac{Q_b}{U \cdot A}
       + \left(T_1 - T_{inf} - \frac{Q_b}{U \cdot A}\right) e^{-t / \tau}
```

**Blower MATI (downO2):**
```latex
C(t) = \max(C_0 - R_{o2} \cdot t, 0)
```

**Blower NYALA (upO2):**
```latex
\tau_b = \frac{V}{F_b}, \quad C^* = C_{in} - \tau_b \cdot R_{o2}
C(t) = \max\left(C^* + (C_0 - C^*) e^{-t / \tau_b}, 0\right)
```

**Exhaust fan MATI (upCO2):**
```latex
C(t) = C_0 + R_{co2} \cdot t
```

**Exhaust fan AKTIF (downCO2):**
```latex
C^* = C_{in} + \frac{V \cdot R_{co2}}{u \cdot F_e}
C(t) = \max\left(C^* + (C_0 - C^*) e^{-\frac{u \cdot F_e \cdot t}{V}}, 0\right)
```

### 1.2 Kontrol PID (di `controllers.py`)

**Error:**
```latex
e = SP - PV              \text{(direct, Suhu & O2)}
e = PV - SP              \text{(reverse, CO2)}
```

**PID diskrit per step:**
```latex
D   = \frac{e - e_{prev}}{\Delta t}
I   = I + e \cdot \Delta t
u   = K_p \cdot e + K_i \cdot I + K_D \cdot D
u   = \text{clip}(u, 0, 100)
```

**Anti-windup:** Jika `u_raw > 100` dan `e > 0`, atau `u_raw < 0` dan `e < 0`,
maka integral `I` tidak diperbarui.

### 1.3 Kontrol Fuzzy Sugeno Orde-0 (di `controllers.py`)

**Inferensi:**
```latex
\Delta u = \frac{\sum w_{ij} \cdot z_{ij}}{\sum w_{ij}}
w_{ij} = \min(\mu_{E_i}(e), \mu_{dE_j}(dE/dt)) \quad \text{(atau product)}
u[k] = \text{clip}(u[k-1] + \Delta u \cdot \Delta t, 0, 100)
```

**Fungsi keanggunaan segitiga:**
```latex
\mu(x) = \max\left(\min\left(\frac{x - a}{b - a}, \frac{c - x}{c - b}\right), 0\right)
```

Himpunan E (error): {NB, NS, ZE, PS, PB}
Himpunan dE (turunan error): {N, Z, P}
Rule base: 15 aturan (E, dE) → C_ij

### 1.4 Kontrol Neural Network (di `controllers.py`, `nn_model.py`)

**Input → Output:**
```latex
\text{Input} : x = [e, dE/dt, SP, PV]
\text{Output}: u = \text{MLP}(x) \quad (0\text{--}100\%)
```

**Forward pass (satu neuron MLP):**
```latex
z = \sum w_i \cdot x_i + b
a = \max(0, z) \quad \text{(aktivasi ReLU)}
```

**Loss function (pelatihan, MSE):**
```latex
L = \frac{1}{N} \sum_{k=1}^{N} (u_k - \hat{u}_k)^2
```

**Scaling (StandardScaler):**
```latex
x_s = \frac{x - \mu_x}{\sigma_x} \quad \text{(input)}
u   = u_s \cdot \sigma_u + \mu_u \quad \text{(output inverse)}
```

### 1.5 Metrik Respons (di `main.py`)

**Response time:**
```latex
t_{\text{resp}} = \text{waktu pertama kali PV mencapai } 63.2\% \text{ dari step}
```

**Rise time:**
```latex
t_{\text{rise}} = \text{waktu PV naik dari } 10\% \text{ ke } 90\% \text{ dari step}
```

**Overshoot:**
```latex
\text{Overshoot} = \frac{\text{Peak} - SP}{|\text{step}|} \times 100
```

**Settling time:**
```latex
t_{\text{settling}} = \text{waktu terakhir keluar dari band } \pm 2\% \text{ dari SP}
```

**Steady-state error:**
```latex
\bar{e} = \frac{1}{N_{\text{tail}}} \sum_{k \in \text{tail}} e_k
```

**IAE / ISE:**
```latex
\text{IAE} = \sum_{k} |e_k| \cdot \Delta t
\text{ISE} = \sum_{k} e_k^2 \cdot \Delta t
```

---

## 2. Visi: Simulator Dinamis

Tujuan: semua properti fisik dan spesifikasi komponen dapat diatur secara
dinamis (bukan hardcode), sehingga simulator merepresentasikan berbagai ukuran
drum kompos dan spesifikasi heater/blower/fan.

Parameter yang dikonfigurasi secara dinamis via `config.json`:
- Ukuran drum: volume rongga udara (`V`), luas permukaan dinding (`A`).
- Kompos: massa (`m`), kapasitas panas spesifik (`cp`).
- Thermal: koefisien perpindahan panas (`U`), suhu lingkungan (`Tamb`),
  kalor biologis (`Qb`).
- Heater: daya maksimum (`P_max`), efisiensi (`eff`), threshold ON/OFF.
- Blower: aliran maksimum (`Fb_max`), threshold ON/OFF.
- Exhaust fan: aliran maksimum (`Fe_max`), threshold ON/OFF.
- Setpoint dan laju konsumsi/produksi O2 & CO2.

Tata cara eksekusi tetap per step waktu:
`sensor -> kontrol (PID / Fuzzy / NN) -> aktuator -> plant -> state baru`

---

## 3. Pemetaan Variabel → Aktuator

| Variabel | Setpoint default | State awal | Aktuator | Arah error |
|----------|-----------------|------------|----------|------------|
| Suhu (TEMP) | 55.0 °C | 50 °C | Heater | Direct: `e = SP - PV` |
| O2 | 21.0 % | 23.0 % | Blower | Direct: `e = SP - PV` |
| CO2 | 2.0 % | 8 % | Exhaust fan | Reverse: `e = PV - SP` |

Logika: suhu/O2 di bawah SP → aktuator naik. CO2 di atas SP → fan naik.

---

## 4. Aktuator ON/OFF (threshold 0.5%)

| Aktuator | OFF | ON |
|----------|-----|-----|
| Heater | Qh = 0 W | `Qh = (u/100) × P_max × eff` |
| Blower | Fb = 0 m³/s | `Fb = (u/100) × Fb_max` |
| Exhaust fan | rasio u = 0 | rasio `u = u/100` |

Kolom CSV `actuator_on` (0/1) menandai kapan menyala;
`actuator_value` = Qh / Fb / rasio fan.

---
