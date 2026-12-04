/* ============================================================
   lcd_i2c.h  -  LCD HD44780 con módulo I2C PCF8574 (sin librerías externas)
   ------------------------------------------------------------
   - Busca sola la dirección (0x20-0x27 / 0x38-0x3F; lo común es 0x27 o 0x3F).
   - NO bloquea: se escribe en un buffer y lcd::servicio() manda a la pantalla
     solo los caracteres que cambiaron, de a pocos por llamada.
   - Cola de mensajes con scroll para textos largos (lcd::mensaje / lcd::tickMensajes).
   - Comparte el bus I2C con el AS5600: usar Wire a 100 kHz (el PCF8574 no
     soporta 400 kHz) y llamar a todo desde el mismo hilo que lee el encoder (loop).
   Definir LCD_COLS / LCD_ROWS antes del #include (por defecto 16x2).
   ============================================================ */
#pragma once
#include <Arduino.h>
#include <Wire.h>

#ifndef LCD_COLS
#define LCD_COLS 16
#endif
#ifndef LCD_ROWS
#define LCD_ROWS 2
#endif

namespace lcd {

uint8_t addr = 0;  // dirección encontrada (0 = no hay pantalla)
bool ok = false;
uint8_t bl = 0x08;  // bit de backlight del PCF8574
uint8_t errores = 0;
char want[LCD_ROWS][LCD_COLS];  // lo que se quiere mostrar
char have[LCD_ROWS][LCD_COLS];  // lo que ya está en la pantalla
uint8_t curR = 255, curC = 255;  // posición del cursor (255 = desconocida)

const uint8_t RS = 0x01, EN = 0x04;
const uint8_t OFFSET[4] = { 0x00, 0x40, (uint8_t)LCD_COLS, (uint8_t)(0x40 + LCD_COLS) };

bool i2cOut(const uint8_t* b, uint8_t n) {
  Wire.beginTransmission(addr);
  Wire.write(b, n);
  if (Wire.endTransmission() != 0) {
    if (++errores >= 10) ok = false;  // se desconectó: deja de intentar
    return false;
  }
  errores = 0;
  return true;
}

// Un byte = 2 nibbles. El pulso de EN va dentro de la misma transmisión I2C
// (cada byte que recibe el PCF8574 cambia sus salidas: EN=1 y después EN=0).
bool enviar(uint8_t v, uint8_t modo) {
  uint8_t hi = (v & 0xF0) | modo | bl;
  uint8_t lo = ((v << 4) & 0xF0) | modo | bl;
  uint8_t b[4] = { (uint8_t)(hi | EN), hi, (uint8_t)(lo | EN), lo };
  return i2cOut(b, 4);
}
void cmd(uint8_t c) {
  enviar(c, 0);
}
void nibbleInit(uint8_t n) {
  uint8_t v = (n << 4) | bl;
  uint8_t b[2] = { (uint8_t)(v | EN), v };
  i2cOut(b, 2);
}

bool responde(uint8_t a) {
  Wire.beginTransmission(a);
  return Wire.endTransmission() == 0;
}

// Busca la pantalla y la inicializa. Devuelve true si la encontró.
bool iniciar() {
  ok = false;
  addr = 0;
  const uint8_t prefer[] = { 0x27, 0x3F };
  for (uint8_t a : prefer)
    if (responde(a)) {
      addr = a;
      break;
    }
  for (uint8_t a = 0x20; !addr && a <= 0x3F; a++) {
    if (a == 0x28) a = 0x38;  // solo rangos del PCF8574 (0x20-27) y PCF8574A (0x38-3F)
    if (responde(a)) addr = a;
  }
  if (!addr) return false;
  ok = true;
  errores = 0;
  delay(50);
  uint8_t b = bl;
  i2cOut(&b, 1);
  nibbleInit(0x3);
  delay(5);
  nibbleInit(0x3);
  delay(5);
  nibbleInit(0x3);
  delay(1);
  nibbleInit(0x2);  // modo 4 bits
  cmd(0x28);        // 4 bits, 2 líneas (también para 4 filas), 5x8
  cmd(0x08);        // display apagado
  cmd(0x01);        // borrar
  delay(3);
  cmd(0x06);  // el cursor avanza a la derecha
  cmd(0x0C);  // display encendido, sin cursor
  memset(have, ' ', sizeof(have));
  memset(want, ' ', sizeof(want));
  curR = curC = 255;
  return ok;
}

// Convierte UTF-8 a caracteres que tiene la ROM del HD44780 (A00)
void asciiLcd(const char* in, char* out, size_t n) {
  size_t j = 0;
  const uint8_t* s = (const uint8_t*)in;
  while (*s && j + 1 < n) {
    uint8_t c = *s++;
    if (c < 0x80) {
      out[j++] = (c < 0x20) ? ' ' : (char)c;
      continue;
    }
    char r = '?';
    if (c == 0xC3 && *s) {
      switch (*s++) {
        case 0xA1: case 0xA0: r = 'a'; break;
        case 0xA9: case 0xA8: r = 'e'; break;
        case 0xAD: case 0xAC: r = 'i'; break;
        case 0xB3: case 0xB2: r = 'o'; break;
        case 0xBA: case 0xB9: r = 'u'; break;
        case 0x81: r = 'A'; break;
        case 0x89: r = 'E'; break;
        case 0x8D: r = 'I'; break;
        case 0x93: r = 'O'; break;
        case 0x9A: r = 'U'; break;
        case 0xB1: case 0x91: r = (char)0xEE; break;  // ñ
        case 0xBC: r = (char)0xF5; break;             // ü
        default: break;
      }
    } else if (c == 0xC2 && *s) {
      r = (*s++ == 0xB0) ? (char)0xDF : '?';  // °
    } else {
      while ((*s & 0xC0) == 0x80) s++;  // otro carácter multibyte: lo salta
    }
    out[j++] = r;
  }
  out[j] = 0;
}

// Escribe una fila completa en el buffer (rellena con espacios). s ya en ASCII de la LCD.
void texto(uint8_t fila, const char* s) {
  if (fila >= LCD_ROWS) return;
  size_t i = 0;
  for (; i < LCD_COLS && s[i]; i++) want[fila][i] = s[i];
  for (; i < LCD_COLS; i++) want[fila][i] = ' ';
}
void textoUtf8(uint8_t fila, const char* s) {
  char t[LCD_COLS * 2 + 1];
  asciiLcd(s, t, sizeof(t));
  texto(fila, t);
}

// Manda a la pantalla hasta 'maxChars' caracteres que cambiaron. Devuelve cuántos mandó.
// (~0,5 ms por carácter a 100 kHz)
int servicio(int maxChars) {
  if (!ok) return 0;
  int n = 0;
  for (uint8_t r = 0; r < LCD_ROWS; r++) {
    for (uint8_t c = 0; c < LCD_COLS; c++) {
      if (want[r][c] == have[r][c]) continue;
      if (n >= maxChars) return n;
      if (curR != r || curC != c) cmd(0x80 | (OFFSET[r] + c));
      if (!enviar((uint8_t)want[r][c], RS)) {
        curR = curC = 255;
        return n;
      }
      have[r][c] = want[r][c];
      curR = r;
      curC = (c + 1 < LCD_COLS) ? c + 1 : 255;
      n++;
    }
  }
  return n;
}
// Escribe todo ya (bloquea unos ms). Para el setup y antes de esperas largas.
void volcar() {
  while (ok && servicio(LCD_COLS * LCD_ROWS) > 0) {}
}

// ---------------- cola de mensajes ----------------
const int QN = 6;
const int MSG_LEN = 100;
const unsigned long T_MIN = 1500;       // tiempo mínimo de un mensaje corto
const unsigned long T_MAX_COLA = 4000;  // si hay mensajes esperando, uno largo se corta acá
const unsigned long T_PAUSA_INI = 1000;
const unsigned long T_PASO = 250;  // scroll: un carácter cada T_PASO
const unsigned long T_PAUSA_FIN = 1000;

char q[QN][MSG_LEN];
int qIni = 0, qCnt = 0;
char ultimo[MSG_LEN] = "";
char cur[MSG_LEN] = "";
bool hayCur = false;
unsigned long tCur = 0, tPaso = 0;
int pos = 0, vueltas = 0;

// Encola un mensaje. pref: "B>", "C>" o "" (sistema). Repetidos seguidos se ignoran.
// Si la cola está llena se descarta el mensaje más viejo que todavía no se mostró.
void mensaje(const char* pref, const char* s) {
  char t[MSG_LEN];
  size_t lp = strlen(pref);
  if (lp >= sizeof(t)) lp = 0;
  memcpy(t, pref, lp);
  asciiLcd(s, t + lp, sizeof(t) - lp);
  if (strcmp(t, ultimo) == 0) return;
  strcpy(ultimo, t);
  if (qCnt == QN) {
    qIni = (qIni + 1) % QN;
    qCnt--;
  }
  strcpy(q[(qIni + qCnt) % QN], t);
  qCnt++;
}

// Muestra la cola en 'fila' (con scroll si el texto es más largo que la pantalla)
void tickMensajes(uint8_t fila) {
  unsigned long ahora = millis();
  if (qCnt) {
    bool listo = true;
    if (hayCur) {
      unsigned long dur = ahora - tCur;
      listo = ((int)strlen(cur) <= LCD_COLS) ? (dur >= T_MIN) : (vueltas > 0 || dur >= T_MAX_COLA);
    }
    if (listo) {
      strcpy(cur, q[qIni]);
      qIni = (qIni + 1) % QN;
      qCnt--;
      hayCur = true;
      tCur = tPaso = ahora;
      pos = vueltas = 0;
    }
  }
  if (!hayCur) return;
  int extra = (int)strlen(cur) - LCD_COLS;
  if (extra > 0) {
    unsigned long dt = ahora - tPaso;
    if (pos == 0) {
      if (dt >= T_PAUSA_INI) {
        pos = 1;
        tPaso = ahora;
      }
    } else if (pos < extra) {
      if (dt >= T_PASO) {
        pos++;
        tPaso = ahora;
      }
    } else if (dt >= T_PAUSA_FIN) {
      pos = 0;
      tPaso = ahora;
      vueltas++;
    }
  }
  texto(fila, cur + pos);
}

}  // namespace lcd
