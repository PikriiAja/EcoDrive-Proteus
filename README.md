# EcoDrive-Proteus

NAMA : AHMAD FIKRI KHAIRU RIJAL

NIM  : 20250120114

PRODI: TEKNIK ELEKTRO


SKEMATIK RANGKAIAN:
<img width="1026" height="509" alt="Screenshot 2026-12-19 212356" src="https://github.com/user-attachments/assets/8b530c0c-e94b-4114-9fe3-0d499d7d2c4b" />



SOURCE CODE:

// ECO-DRIVE: Kendali Motor DC dengan Driver L298 (Proteus)


// Konfigurasi Pin 
const uint8_t PIN_IN1_MAJU   = 10;  // D10 (~10) to L298 IN1 (pin 5)
const uint8_t PIN_IN2_MUNDUR = 9;   // D9  (~9)  to L298 IN2 (pin 7)

// Batas PWM (0 s/d 255)
const uint8_t PWM_MIN         = 0;
const uint8_t PWM_MAKS_MAJU   = 255;  // maks kecepatan maju
const uint8_t PWM_MAKS_MUNDUR = 127;  // maks kecepatan mundur

// Durasi Setiap Fase (dalam milidetik)
const unsigned long DURASI_DIAM_AWAL_MS         = 2000UL;  // 2 detik
const unsigned long DURASI_MAJU_AKSELERASI_MS   = 4000UL;  // 4 detik
const unsigned long DURASI_MAJU_KONSTAN_MS      = 3000UL;  // 3 detik
const unsigned long DURASI_MAJU_DESELERASI_MS   = 4000UL;  // 4 detik
const unsigned long DURASI_JEDA_BALIK_MS        = 1000UL;  // 1 detik
const unsigned long DURASI_MUNDUR_AKSELERASI_MS = 2000UL;  // 2 detik
const unsigned long DURASI_MUNDUR_KONSTAN_MS    = 3000UL;  // 3 detik
const unsigned long DURASI_MUNDUR_DESELERASI_MS = 2000UL;  //2 detik

// Kode Arah Motor 
const uint8_t ARAH_BERHENTI = 0;
const uint8_t ARAH_MAJU     = 1;
const uint8_t ARAH_MUNDUR   = 2;

// Kode Fase Siklus 
const uint8_t FASE_1_DIAM_AWAL         = 0;
const uint8_t FASE_2_MAJU_AKSELERASI   = 1;
const uint8_t FASE_3_MAJU_KONSTAN      = 2;
const uint8_t FASE_4_MAJU_DESELERASI   = 3;
const uint8_t FASE_5_JEDA_BALIK        = 4;
const uint8_t FASE_6_MUNDUR_AKSELERASI = 5;
const uint8_t FASE_7_MUNDUR_KONSTAN    = 6;
const uint8_t FASE_8_MUNDUR_DESELERASI = 7;
const uint8_t JUMLAH_FASE              = 8;

const unsigned long DURASI_FASE_MS[JUMLAH_FASE] = {
  DURASI_DIAM_AWAL_MS,
  DURASI_MAJU_AKSELERASI_MS,
  DURASI_MAJU_KONSTAN_MS,
  DURASI_MAJU_DESELERASI_MS,
  DURASI_JEDA_BALIK_MS,
  DURASI_MUNDUR_AKSELERASI_MS,
  DURASI_MUNDUR_KONSTAN_MS,
  DURASI_MUNDUR_DESELERASI_MS
};

// Konfigurasi Log CSV ke Virtual Terminal
const bool AKTIFKAN_LOG_SERIAL     = true;
const unsigned long BAUD_SERIAL    = 9600UL;
const unsigned long INTERVAL_LOG_MS = 250UL;

// Variabel Status Global
uint8_t faseAktif              = FASE_1_DIAM_AWAL;
unsigned long waktuMulaiFase   = 0;
unsigned long waktuLogTerakhir = 0;
uint8_t arahTerakhir           = ARAH_BERHENTI;
uint8_t pwmTerakhir            = 0;

void setup() {
  pinMode(PIN_IN1_MAJU, OUTPUT);
  pinMode(PIN_IN2_MUNDUR, OUTPUT);

  // kedua input LOW (motor diam) saat startup
  digitalWrite(PIN_IN1_MAJU, LOW);
  digitalWrite(PIN_IN2_MUNDUR, LOW);

  if (AKTIFKAN_LOG_SERIAL) {
    Serial.begin(BAUD_SERIAL);
    Serial.println("waktu_ms,fase,arah,pwm,persen");
  }

  waktuMulaiFase = millis();
  waktuLogTerakhir = waktuMulaiFase;
}

void loop() {
  unsigned long waktuSekarang = millis();

  perbaruiFase(waktuSekarang);

  unsigned long waktuBerjalan = waktuSekarang - waktuMulaiFase;
  uint8_t arahTarget = ambilArahFase(faseAktif);
  uint8_t pwmTarget  = hitungPwmFase(faseAktif, waktuBerjalan);

  gerakkanMotor(arahTarget, pwmTarget);
  perbaruiLogSerial(waktuSekarang, faseAktif, arahTarget, pwmTarget);
}

// Mengecek apakah durasi fase aktif sudah selesai lalu lanjut ke fase berikutnya
void perbaruiFase(unsigned long waktuSekarang) {
  if (waktuSekarang - waktuMulaiFase >= DURASI_FASE_MS[faseAktif]) {
    faseAktif = (faseAktif + 1) % JUMLAH_FASE;
    // Reset waktu dari waktuSekarang agar fase jeda keamanan tidak pernah terlewati
    waktuMulaiFase = waktuSekarang;
  }
}

// Menentukan arah putar motor berdasarkan fase aktif
uint8_t ambilArahFase(uint8_t fase) {
  switch (fase) {
    case FASE_2_MAJU_AKSELERASI:
    case FASE_3_MAJU_KONSTAN:
    case FASE_4_MAJU_DESELERASI:
      return ARAH_MAJU;

    case FASE_6_MUNDUR_AKSELERASI:
    case FASE_7_MUNDUR_KONSTAN:
    case FASE_8_MUNDUR_DESELERASI:
      return ARAH_MUNDUR;

    case FASE_1_DIAM_AWAL:
    case FASE_5_JEDA_BALIK:
    default:
      return ARAH_BERHENTI;
  }
}


uint8_t hitungPwmLinear(unsigned long waktuBerjalan,
                        unsigned long durasi,
                        uint8_t pwmAwal,
                        uint8_t pwmAkhir) {
  if (durasi == 0UL || waktuBerjalan >= durasi) {
    return pwmAkhir;
  }

  if (pwmAkhir >= pwmAwal) {
    unsigned long selisih = (unsigned long)(pwmAkhir - pwmAwal);
    return (uint8_t)(pwmAwal + (waktuBerjalan * selisih) / durasi);
  } else {
    unsigned long selisih = (unsigned long)(pwmAwal - pwmAkhir);
    return (uint8_t)(pwmAwal - (waktuBerjalan * selisih) / durasi);
  }
}

// Menghitung nilai PWM target (0..255) sesuai fase dan waktu berjalan di fase tsb
uint8_t hitungPwmFase(uint8_t fase, unsigned long waktuBerjalan) {
  switch (fase) {
    case FASE_1_DIAM_AWAL:
      return PWM_MIN;

    case FASE_2_MAJU_AKSELERASI:
      return hitungPwmLinear(waktuBerjalan, DURASI_MAJU_AKSELERASI_MS, PWM_MIN, PWM_MAKS_MAJU);

    case FASE_3_MAJU_KONSTAN:
      return PWM_MAKS_MAJU;

    case FASE_4_MAJU_DESELERASI:
      return hitungPwmLinear(waktuBerjalan, DURASI_MAJU_DESELERASI_MS, PWM_MAKS_MAJU, PWM_MIN);

    case FASE_5_JEDA_BALIK:
      return PWM_MIN;

    case FASE_6_MUNDUR_AKSELERASI:
      return hitungPwmLinear(waktuBerjalan, DURASI_MUNDUR_AKSELERASI_MS, PWM_MIN, PWM_MAKS_MUNDUR);

    case FASE_7_MUNDUR_KONSTAN:
      return PWM_MAKS_MUNDUR;

    case FASE_8_MUNDUR_DESELERASI:
      return hitungPwmLinear(waktuBerjalan, DURASI_MUNDUR_DESELERASI_MS, PWM_MAKS_MUNDUR, PWM_MIN);

    default:
      return PWM_MIN;
  }
}

// Mengendalikan pin IN1/IN2 L298
void gerakkanMotor(uint8_t arah, uint8_t nilaiPwm) {
  // saat PWM 0, paksa kedua input LOW (rem cepat)
  if (nilaiPwm == PWM_MIN) {
    arah = ARAH_BERHENTI;
  }

  if (arah == arahTerakhir && nilaiPwm == pwmTerakhir) {
    return;
  }

  // Pastikan kedua pin LOW dulu jika terjadi perpindahan arah berlawanan
  if ((arah == ARAH_MAJU && arahTerakhir == ARAH_MUNDUR) ||
      (arah == ARAH_MUNDUR && arahTerakhir == ARAH_MAJU)) {
    digitalWrite(PIN_IN1_MAJU, LOW);
    digitalWrite(PIN_IN2_MUNDUR, LOW);
  }

  if (arah == ARAH_MAJU) {
    digitalWrite(PIN_IN2_MUNDUR, LOW);
    analogWrite(PIN_IN1_MAJU, nilaiPwm);
  } else if (arah == ARAH_MUNDUR) {
    digitalWrite(PIN_IN1_MAJU, LOW);
    analogWrite(PIN_IN2_MUNDUR, nilaiPwm);
  } else {
    digitalWrite(PIN_IN1_MAJU, LOW);
    digitalWrite(PIN_IN2_MUNDUR, LOW);
  }

  arahTerakhir = arah;
  pwmTerakhir  = nilaiPwm;
}

const char* namaArah(uint8_t arah) {
  if (arah == ARAH_MAJU)   return "MAJU";
  if (arah == ARAH_MUNDUR) return "MUNDUR";
  return "BERHENTI";
}

// kirim log CSV (waktu_ms,fase,arah,pwm,persen) ke Virtual Terminal
void perbaruiLogSerial(unsigned long waktuSekarang, uint8_t fase, uint8_t arah, uint8_t pwm) {
  if (!AKTIFKAN_LOG_SERIAL) {
    return;
  }
  if (waktuSekarang - waktuLogTerakhir < INTERVAL_LOG_MS) {
    return;
  }
  waktuLogTerakhir = waktuSekarang;

  uint8_t persen = (uint8_t)(((unsigned long)pwm * 100UL + (PWM_MAKS_MAJU / 2)) / PWM_MAKS_MAJU);

  Serial.print(waktuSekarang);
  Serial.print(',');
  Serial.print(fase + 1);  // Ditampilkan 1 s/d 8 sesuai tabel penugasan
  Serial.print(',');
  Serial.print(namaArah(arah));
  Serial.print(',');
  Serial.print(pwm);
  Serial.print(',');
  Serial.println(persen);
}deproteus.ino…]()

{
  // ECO-DRIVE: Kendali Motor DC dengan Driver L298 (Proteus)


  // Konfigurasi Pin 
  const uint8_t PIN_IN1_MAJU   = 10;  // D10 (~10) to L298 IN1 (pin 5)
  const uint8_t PIN_IN2_MUNDUR = 9;   // D9  (~9)  to L298 IN2 (pin 7)

  // Batas PWM (0 s/d 255)
  const uint8_t PWM_MIN         = 0;
  const uint8_t PWM_MAKS_MAJU   = 255;  // maks kecepatan maju
  const uint8_t PWM_MAKS_MUNDUR = 127;  // maks kecepatan mundur

  // Durasi Setiap Fase (dalam milidetik)
  const unsigned long DURASI_DIAM_AWAL_MS         = 2000UL;  // 2 detik
  const unsigned long DURASI_MAJU_AKSELERASI_MS   = 4000UL;  // 4 detik
  const unsigned long DURASI_MAJU_KONSTAN_MS      = 3000UL;  // 3 detik
  const unsigned long DURASI_MAJU_DESELERASI_MS   = 4000UL;  // 4 detik
  const unsigned long DURASI_JEDA_BALIK_MS        = 1000UL;  // 1 detik
  const unsigned long DURASI_MUNDUR_AKSELERASI_MS = 2000UL;  // 2 detik
  const unsigned long DURASI_MUNDUR_KONSTAN_MS    = 3000UL;  // 3 detik
  const unsigned long DURASI_MUNDUR_DESELERASI_MS = 2000UL;  //2 detik

  // Kode Arah Motor 
  const uint8_t ARAH_BERHENTI = 0;
  const uint8_t ARAH_MAJU     = 1;
  const uint8_t ARAH_MUNDUR   = 2;

  // Kode Fase Siklus 
  const uint8_t FASE_1_DIAM_AWAL         = 0;
  const uint8_t FASE_2_MAJU_AKSELERASI   = 1;
  const uint8_t FASE_3_MAJU_KONSTAN      = 2;
  const uint8_t FASE_4_MAJU_DESELERASI   = 3;
  const uint8_t FASE_5_JEDA_BALIK        = 4;
  const uint8_t FASE_6_MUNDUR_AKSELERASI = 5;
  const uint8_t FASE_7_MUNDUR_KONSTAN    = 6;
  const uint8_t FASE_8_MUNDUR_DESELERASI = 7;
  const uint8_t JUMLAH_FASE              = 8;

  const unsigned long DURASI_FASE_MS[JUMLAH_FASE] = {
    DURASI_DIAM_AWAL_MS,
    DURASI_MAJU_AKSELERASI_MS,
    DURASI_MAJU_KONSTAN_MS,
    DURASI_MAJU_DESELERASI_MS,
    DURASI_JEDA_BALIK_MS,
    DURASI_MUNDUR_AKSELERASI_MS,
    DURASI_MUNDUR_KONSTAN_MS,
    DURASI_MUNDUR_DESELERASI_MS
  };

  // Konfigurasi Log CSV ke Virtual Terminal
  const bool AKTIFKAN_LOG_SERIAL     = true;
  const unsigned long BAUD_SERIAL    = 9600UL;
  const unsigned long INTERVAL_LOG_MS = 250UL;

  // Variabel Status Global
  uint8_t faseAktif              = FASE_1_DIAM_AWAL;
  unsigned long waktuMulaiFase   = 0;
  unsigned long waktuLogTerakhir = 0;
  uint8_t arahTerakhir           = ARAH_BERHENTI;
  uint8_t pwmTerakhir            = 0;

  void setup() {
    pinMode(PIN_IN1_MAJU, OUTPUT);
    pinMode(PIN_IN2_MUNDUR, OUTPUT);

    // kedua input LOW (motor diam) saat startup
    digitalWrite(PIN_IN1_MAJU, LOW);
    digitalWrite(PIN_IN2_MUNDUR, LOW);

    if (AKTIFKAN_LOG_SERIAL) {
      Serial.begin(BAUD_SERIAL);
      Serial.println("waktu_ms,fase,arah,pwm,persen");
    }

    waktuMulaiFase = millis();
    waktuLogTerakhir = waktuMulaiFase;
  }

  void loop() {
    unsigned long waktuSekarang = millis();

    perbaruiFase(waktuSekarang);

    unsigned long waktuBerjalan = waktuSekarang - waktuMulaiFase;
    uint8_t arahTarget = ambilArahFase(faseAktif);
    uint8_t pwmTarget  = hitungPwmFase(faseAktif, waktuBerjalan);

    gerakkanMotor(arahTarget, pwmTarget);
    perbaruiLogSerial(waktuSekarang, faseAktif, arahTarget, pwmTarget);
  }

  // Mengecek apakah durasi fase aktif sudah selesai lalu lanjut ke fase berikutnya
  void perbaruiFase(unsigned long waktuSekarang) {
    if (waktuSekarang - waktuMulaiFase >= DURASI_FASE_MS[faseAktif]) {
      faseAktif = (faseAktif + 1) % JUMLAH_FASE;
      // Reset waktu dari waktuSekarang agar fase jeda keamanan tidak pernah terlewati
      waktuMulaiFase = waktuSekarang;
    }
  }

  // Menentukan arah putar motor berdasarkan fase aktif
  uint8_t ambilArahFase(uint8_t fase) {
     switch (fase) {
      case FASE_2_MAJU_AKSELERASI:
      case FASE_3_MAJU_KONSTAN:
      case FASE_4_MAJU_DESELERASI:
        return ARAH_MAJU;

      case FASE_6_MUNDUR_AKSELERASI:
      case FASE_7_MUNDUR_KONSTAN:
      case FASE_8_MUNDUR_DESELERASI:
        return ARAH_MUNDUR;

      case FASE_1_DIAM_AWAL:
      case FASE_5_JEDA_BALIK:
      default:
        return ARAH_BERHENTI;
    }
  }


  uint8_t hitungPwmLinear(unsigned long waktuBerjalan,
                          unsigned long durasi,
                          uint8_t pwmAwal,
                          uint8_t pwmAkhir) {
    if (durasi == 0UL || waktuBerjalan >= durasi) {
      return pwmAkhir;
    }

    if (pwmAkhir >= pwmAwal) {
      unsigned long selisih = (unsigned long)(pwmAkhir - pwmAwal);
      return (uint8_t)(pwmAwal + (waktuBerjalan * selisih) / durasi);
    } else {
      unsigned long selisih = (unsigned long)(pwmAwal - pwmAkhir);
      return (uint8_t)(pwmAwal - (waktuBerjalan * selisih) / durasi);
    }
  }

  // Menghitung nilai PWM target (0..255) sesuai fase dan waktu berjalan di fase tsb
  uint8_t hitungPwmFase(uint8_t fase, unsigned long waktuBerjalan) {
    switch (fase) {
      case FASE_1_DIAM_AWAL:
        return PWM_MIN;

      case FASE_2_MAJU_AKSELERASI:
        return hitungPwmLinear(waktuBerjalan, DURASI_MAJU_AKSELERASI_MS, PWM_MIN, PWM_MAKS_MAJU);

      case FASE_3_MAJU_KONSTAN:
        return PWM_MAKS_MAJU;

      case FASE_4_MAJU_DESELERASI:
        return hitungPwmLinear(waktuBerjalan, DURASI_MAJU_DESELERASI_MS, PWM_MAKS_MAJU, PWM_MIN);

      case FASE_5_JEDA_BALIK:
        return PWM_MIN;

      case FASE_6_MUNDUR_AKSELERASI:
        return hitungPwmLinear(waktuBerjalan, DURASI_MUNDUR_AKSELERASI_MS, PWM_MIN, PWM_MAKS_MUNDUR);

      case FASE_7_MUNDUR_KONSTAN:
        return PWM_MAKS_MUNDUR;

      case FASE_8_MUNDUR_DESELERASI:
        return hitungPwmLinear(waktuBerjalan, DURASI_MUNDUR_DESELERASI_MS, PWM_MAKS_MUNDUR, PWM_MIN);

      default:
        return PWM_MIN;
    }
  }

  // Mengendalikan pin IN1/IN2 L298
  void gerakkanMotor(uint8_t arah, uint8_t nilaiPwm) {
    // saat PWM 0, paksa kedua input LOW (rem cepat)
    if (nilaiPwm == PWM_MIN) {
      arah = ARAH_BERHENTI;
    }

    if (arah == arahTerakhir && nilaiPwm == pwmTerakhir) {
      return;
    }

    // Pastikan kedua pin LOW dulu jika terjadi perpindahan arah berlawanan
   if ((arah == ARAH_MAJU && arahTerakhir == ARAH_MUNDUR) ||
      (arah == ARAH_MUNDUR && arahTerakhir == ARAH_MAJU)) {
      digitalWrite(PIN_IN1_MAJU, LOW);
      digitalWrite(PIN_IN2_MUNDUR, LOW);
    }

    if (arah == ARAH_MAJU) {
      digitalWrite(PIN_IN2_MUNDUR, LOW);
      analogWrite(PIN_IN1_MAJU, nilaiPwm);
    } else if (arah == ARAH_MUNDUR) {
      digitalWrite(PIN_IN1_MAJU, LOW);
      analogWrite(PIN_IN2_MUNDUR, nilaiPwm);
    } else {
      digitalWrite(PIN_IN1_MAJU, LOW);
      digitalWrite(PIN_IN2_MUNDUR, LOW);
    }

    arahTerakhir = arah;
    pwmTerakhir  = nilaiPwm;
  }

  const char* namaArah(uint8_t arah) {
    if (arah == ARAH_MAJU)   return "MAJU";
    if (arah == ARAH_MUNDUR) return "MUNDUR";
    return "BERHENTI";
  }

  // kirim log CSV (waktu_ms,fase,arah,pwm,persen) ke Virtual Terminal
  void perbaruiLogSerial(unsigned long waktuSekarang, uint8_t fase, uint8_t arah, uint8_t pwm) {
    if (!AKTIFKAN_LOG_SERIAL) {
      return;
    }
    if (waktuSekarang - waktuLogTerakhir < INTERVAL_LOG_MS) {
      return;
    }
    waktuLogTerakhir = waktuSekarang;

    uint8_t persen = (uint8_t)(((unsigned long)pwm * 100UL + (PWM_MAKS_MAJU / 2)) / PWM_MAKS_MAJU);

    Serial.print(waktuSekarang);
    Serial.print(',');
    Serial.print(fase + 1);  // Ditampilkan 1 s/d 8 sesuai tabel penugasan
    Serial.print(',');
    Serial.print(namaArah(arah));
    Serial.print(',');
    Serial.print(pwm);
    Serial.print(',');
    Serial.println(persen);
  }
}
