/*
 * ============================================================================
 *  GPS serie (NMEA) + ESP32-C3 + ESP-IDF
 * ============================================================================
 *  Conexiones:
 *    GPS VCC -> 3V3        GPS GND -> GND
 *    GPS TX  -> GPIO4 (RX de la ESP32-C3)
 *    GPS RX  -> GPIO5 (TX de la ESP32-C3)
 *
 *  Compilar y grabar:  idf.py build flash monitor
 *
 *  Lee las frases NMEA del GPS por UART1, las decodifica (GGA, RMC y GSV)
 *  y cada 1 segundo muestra posición, altitud, velocidad, satélites, HDOP,
 *  fecha/hora de Argentina y un link de Google Maps.
 * ============================================================================
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_timer.h"

// ----------------------------------------------------------------------------
// Configuración
// ----------------------------------------------------------------------------
#define DEBUG_NMEA            0      // 1 = imprime las frases NMEA crudas que llegan del GPS

#define GPS_UART_NUM          UART_NUM_1
#define GPS_BAUD              9600   // Velocidad del GPS (9600 es la típica de fábrica)
#define GPS_RX_PIN            4      // RX de la ESP32 <- TX del GPS
#define GPS_TX_PIN            5      // TX de la ESP32 -> RX del GPS

#define ZONA_HORARIA          (-3)   // Argentina: UTC-3 (sin horario de verano)
#define INTERVALO_MS          1000   // Cada cuánto se muestra la información
#define TIMEOUT_SIN_DATOS_MS  5000   // Tiempo sin caracteres antes de avisar
#define FIX_MAX_EDAD_MS       3000   // Posición más vieja que esto = sin fix
#define GSV_MAX_EDAD_MS       5000   // Datos de satélites en vista más viejos se descartan

#define UART_RX_BUF           1024   // Buffer interno del driver UART
#define MAX_LINEA             128    // Largo máximo de una frase NMEA (el estándar dice 82)
#define MAX_CAMPOS            24     // Campos máximos por frase
#define MAX_CONSTELACIONES    6      // GP, GL, GA, GB, BD, GQ...

// ----------------------------------------------------------------------------
// Estado del GPS
// ----------------------------------------------------------------------------
typedef struct {
    double  lat, lng;     bool pos_valida;  int64_t pos_ms;   // Posición y cuándo llegó
    double  alt;          bool alt_valida;                    // Altitud (m)
    double  kmh;          bool vel_valida;                    // Velocidad (km/h)
    int     sats_usados;  bool sats_validos;                  // Satélites usados en el fix
    double  hdop;         bool hdop_valido;                   // Precisión horizontal
    int     hora, min, seg;   bool hora_valida;               // Hora UTC
    int     dia, mes, anio;   bool fecha_valida;              // Fecha UTC
} gps_t;

// Satélites en vista, informados por las frases GSV (una por constelación)
typedef struct {
    char    talker[3];    // "GP" = GPS, "GL" = GLONASS, "GA" = Galileo, "GB"/"BD" = BeiDou
    int     en_vista;
    int64_t ms;
} gsv_t;

static gps_t gps;
static gsv_t gsv[MAX_CONSTELACIONES];

// Estadísticas para diagnóstico
static uint32_t chars_rx;     // Caracteres recibidos del GPS
static uint32_t frases_ok;    // Frases con checksum correcto
static uint32_t frases_mal;   // Frases con checksum incorrecto o basura

static int64_t ahora_ms(void)
{
    return esp_timer_get_time() / 1000;
}

// ----------------------------------------------------------------------------
// Utilidades de parseo
// ----------------------------------------------------------------------------
static int hex_a_int(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    c |= 0x20;  // a minúscula
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

static int dos_digitos(const char *s)
{
    return (s[0] - '0') * 10 + (s[1] - '0');
}

// Verifica "$....*HH": el XOR de todo lo que está entre '$' y '*' debe dar HH.
// Si está bien, corta la frase en el '*' para que no moleste al separar campos.
static bool verificar_checksum(char *linea)
{
    if (linea[0] != '$') return false;
    char *ast = strchr(linea, '*');
    if (!ast || !ast[1] || !ast[2]) return false;

    uint8_t cs = 0;
    for (char *p = linea + 1; p < ast; p++) cs ^= (uint8_t)*p;

    int h = hex_a_int(ast[1]), l = hex_a_int(ast[2]);
    if (h < 0 || l < 0 || cs != ((h << 4) | l)) return false;

    *ast = '\0';
    return true;
}

// Separa por comas respetando campos vacíos (strtok se los saltearía).
static int separar_campos(char *s, char *campos[], int max)
{
    int n = 0;
    campos[n++] = s;
    for (; *s && n < max; s++) {
        if (*s == ',') {
            *s = '\0';
            campos[n++] = s + 1;
        }
    }
    return n;
}

// NMEA da "ddmm.mmmm" (lat) o "dddmm.mmmm" (lon) + hemisferio. Lo pasa a grados decimales.
static bool parsear_coordenada(const char *valor, const char *hemisferio, double *salida)
{
    if (!*valor || !*hemisferio) return false;
    double v = strtod(valor, NULL);
    int grados = (int)(v / 100);
    double decimal = grados + (v - grados * 100) / 60.0;
    if (*hemisferio == 'S' || *hemisferio == 'W') decimal = -decimal;
    *salida = decimal;
    return true;
}

// "hhmmss.ss"
static void parsear_hora(const char *s)
{
    if (strlen(s) < 6) return;
    int h = dos_digitos(s), m = dos_digitos(s + 2), sg = dos_digitos(s + 4);
    if (h > 23 || m > 59 || sg > 60) return;
    gps.hora = h; gps.min = m; gps.seg = sg;
    gps.hora_valida = true;
}

static void guardar_posicion(char *lat, char *ns, char *lon, char *ew)
{
    double la, lo;
    if (parsear_coordenada(lat, ns, &la) && parsear_coordenada(lon, ew, &lo)) {
        gps.lat = la;
        gps.lng = lo;
        gps.pos_valida = true;
        gps.pos_ms = ahora_ms();
    }
}

// ----------------------------------------------------------------------------
// Frases NMEA
// ----------------------------------------------------------------------------
// GGA: hora, posición, calidad de fix, satélites usados, HDOP, altitud
//   $xxGGA,hhmmss.ss,lat,N,lon,W,calidad,sats,hdop,alt,M,...
static void procesar_gga(char **c, int n)
{
    if (n < 10) return;
    parsear_hora(c[1]);
    if (*c[7]) { gps.sats_usados = atoi(c[7]);      gps.sats_validos = true; }
    if (*c[8]) { gps.hdop        = strtod(c[8], 0); gps.hdop_valido  = true; }

    int calidad = atoi(c[6]);   // 0 = sin fix
    if (calidad > 0) {
        guardar_posicion(c[2], c[3], c[4], c[5]);
        if (*c[9]) { gps.alt = strtod(c[9], NULL); gps.alt_valida = true; }
    }
}

// RMC: hora, estado (A=válido / V=inválido), posición, velocidad (nudos), fecha
//   $xxRMC,hhmmss.ss,A,lat,N,lon,W,nudos,rumbo,ddmmyy,...
static void procesar_rmc(char **c, int n)
{
    if (n < 10) return;
    parsear_hora(c[1]);

    if (strlen(c[9]) >= 6) {
        int d = dos_digitos(c[9]), m = dos_digitos(c[9] + 2), a = 2000 + dos_digitos(c[9] + 4);
        if (d >= 1 && d <= 31 && m >= 1 && m <= 12) {
            gps.dia = d; gps.mes = m; gps.anio = a;
            gps.fecha_valida = true;
        }
    }

    if (c[2][0] == 'A') {
        guardar_posicion(c[3], c[4], c[5], c[6]);
        if (*c[7]) { gps.kmh = strtod(c[7], NULL) * 1.852; gps.vel_valida = true; }
    }
}

// GSV: satélites en vista de una constelación (campo 3)
//   $xxGSV,total_msgs,num_msg,sats_en_vista,...
static void procesar_gsv(const char *talker, char **c, int n)
{
    if (n < 4 || !*c[3]) return;

    // Busca la constelación; si no está, usa el lugar libre o el más viejo
    int idx = 0;
    for (int i = 0; i < MAX_CONSTELACIONES; i++) {
        if (strcmp(gsv[i].talker, talker) == 0) { idx = i; break; }
        if (gsv[i].ms < gsv[idx].ms) idx = i;
    }
    strncpy(gsv[idx].talker, talker, sizeof(gsv[idx].talker) - 1);
    gsv[idx].en_vista = atoi(c[3]);
    gsv[idx].ms = ahora_ms();
}

static int satelites_en_vista(void)
{
    int total = 0;
    int64_t t = ahora_ms();
    for (int i = 0; i < MAX_CONSTELACIONES; i++) {
        if (gsv[i].talker[0] && t - gsv[i].ms < GSV_MAX_EDAD_MS) total += gsv[i].en_vista;
    }
    return total;
}

static void procesar_linea(char *linea)
{
#if DEBUG_NMEA
    printf("%s\n", linea);   // Frase NMEA cruda
#endif
    if (!verificar_checksum(linea)) {
        frases_mal++;
        return;
    }
    frases_ok++;

    char *campos[MAX_CAMPOS];
    int n = separar_campos(linea + 1, campos, MAX_CAMPOS);

    // campos[0] es la dirección, ej. "GPGGA" / "GNRMC": 2 letras de talker + 3 de tipo
    const char *dir = campos[0];
    size_t largo = strlen(dir);
    if (largo < 5) return;
    const char *tipo = dir + largo - 3;
    char talker[3] = { dir[0], dir[1], '\0' };

    if      (strcmp(tipo, "GGA") == 0) procesar_gga(campos, n);
    else if (strcmp(tipo, "RMC") == 0) procesar_rmc(campos, n);
    else if (strcmp(tipo, "GSV") == 0) procesar_gsv(talker, campos, n);
}

// ----------------------------------------------------------------------------
// Zona horaria (corrige día/mes/año cuando la resta cruza la medianoche)
// ----------------------------------------------------------------------------
static bool es_bisiesto(int a)
{
    return (a % 4 == 0 && a % 100 != 0) || (a % 400 == 0);
}

static int dias_del_mes(int mes, int anio)
{
    static const uint8_t dias[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    return (mes == 2 && es_bisiesto(anio)) ? 29 : dias[mes - 1];
}

static void aplicar_zona_horaria(int *anio, int *mes, int *dia, int *hora, int offset)
{
    *hora += offset;
    while (*hora < 0) {           // Retrocede un día
        *hora += 24;
        if (--(*dia) < 1) {
            if (--(*mes) < 1) { *mes = 12; (*anio)--; }
            *dia = dias_del_mes(*mes, *anio);
        }
    }
    while (*hora >= 24) {         // Avanza un día
        *hora -= 24;
        if (++(*dia) > dias_del_mes(*mes, *anio)) {
            *dia = 1;
            if (++(*mes) > 12) { *mes = 1; (*anio)++; }
        }
    }
}

// ----------------------------------------------------------------------------
// Reportes
// ----------------------------------------------------------------------------
static void imprimir_fecha_hora_local(void)
{
    if (!gps.fecha_valida || !gps.hora_valida) {
        printf("Fecha/hora   : (todavía no disponible)\n");
        return;
    }
    int anio = gps.anio, mes = gps.mes, dia = gps.dia, hora = gps.hora;
    aplicar_zona_horaria(&anio, &mes, &dia, &hora, ZONA_HORARIA);
    printf("Fecha/hora   : %02d/%02d/%04d %02d:%02d:%02d (UTC%+d)\n",
           dia, mes, anio, hora, gps.min, gps.seg, ZONA_HORARIA);
}

static void imprimir_con_fix(void)
{
    printf("----------------- GPS con FIX -----------------\n");
    printf("Latitud      : %.6f\n", gps.lat);
    printf("Longitud     : %.6f\n", gps.lng);

    if (gps.alt_valida) printf("Altitud      : %.1f m\n", gps.alt);
    else                printf("Altitud      : (no disponible)\n");

    if (gps.vel_valida) printf("Velocidad    : %.1f km/h\n", gps.kmh);
    else                printf("Velocidad    : (no disponible)\n");

    printf("Satélites    : %d usados / %d en vista\n",
           gps.sats_validos ? gps.sats_usados : 0, satelites_en_vista());

    if (gps.hdop_valido) printf("HDOP         : %.2f\n", gps.hdop);
    else                 printf("HDOP         : (no disponible)\n");

    imprimir_fecha_hora_local();
    printf("Google Maps  : https://www.google.com/maps?q=%.6f,%.6f\n\n", gps.lat, gps.lng);
}

static void imprimir_sin_fix(void)
{
    printf("Buscando satélites... en vista: %d | caracteres recibidos: %" PRIu32
           " | frases OK: %" PRIu32 " | frases con error: %" PRIu32 "\n",
           satelites_en_vista(), chars_rx, frases_ok, frases_mal);
}

static void imprimir_aviso_sin_datos(void)
{
    printf("\n");
    printf("**************************************************************\n");
    printf("*  ATENCION: no llega ningún dato del GPS.                    *\n");
    printf("*  Revisá:                                                    *\n");
    printf("*   - Cableado: GPS TX -> GPIO4 y GPS RX -> GPIO5             *\n");
    printf("*     (lo más común es tener TX/RX invertidos).               *\n");
    printf("*   - Alimentación: VCC a 3V3 y GND a GND.                    *\n");
    printf("*   - Velocidad: GPS_BAUD = %-6d (probá 4800/9600/38400/115200)\n", GPS_BAUD);
    printf("**************************************************************\n\n");
}

static void imprimir_aviso_baudios(void)
{
    // Llegan caracteres pero ninguna frase válida: casi seguro baudios incorrectos
    printf("AVISO: llegaron %" PRIu32 " caracteres pero ninguna frase NMEA válida. "
           "Probablemente GPS_BAUD (%d) no coincide con la del módulo.\n", chars_rx, GPS_BAUD);
}

static void reportar(int64_t ms_desde_inicio)
{
    bool sin_datos   = ms_desde_inicio > TIMEOUT_SIN_DATOS_MS && chars_rx == 0;
    bool baudios_mal = chars_rx > 500 && frases_ok == 0;
    bool hay_fix     = gps.pos_valida && (ahora_ms() - gps.pos_ms) < FIX_MAX_EDAD_MS;

    if      (sin_datos)   imprimir_aviso_sin_datos();
    else if (baudios_mal) imprimir_aviso_baudios();
    else if (hay_fix)     imprimir_con_fix();
    else                  imprimir_sin_fix();
}

// ----------------------------------------------------------------------------
// Programa principal
// ----------------------------------------------------------------------------
void app_main(void)
{
    // UART1: 8 bits, sin paridad, 1 bit de stop, pines RX/TX elegidos
    const uart_config_t cfg = {
        .baud_rate  = GPS_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(GPS_UART_NUM, UART_RX_BUF * 2, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(GPS_UART_NUM, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(GPS_UART_NUM, GPS_TX_PIN, GPS_RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    printf("\n=== GPS + ESP32-C3 + ESP-IDF ===\n");
    printf("UART1: RX=GPIO%d, TX=GPIO%d, %d baudios\n", GPS_RX_PIN, GPS_TX_PIN, GPS_BAUD);
#if DEBUG_NMEA
    printf("Modo depuración ACTIVO: se muestran las frases NMEA crudas.\n");
#endif
    printf("\n");

    uint8_t buf[256];
    char linea[MAX_LINEA];
    int largo = 0;
    int64_t inicio = ahora_ms();
    int64_t ultimo_reporte = inicio;

    while (1) {
        // 1) Leer lo que haya llegado (espera como máximo 50 ms)
        int n = uart_read_bytes(GPS_UART_NUM, buf, sizeof(buf), pdMS_TO_TICKS(50));
        for (int i = 0; i < n; i++) {
            char ch = (char)buf[i];
            chars_rx++;

            if (ch == '$') largo = 0;            // Empieza una frase nueva
            if (ch == '\r') continue;
            if (ch == '\n') {                    // Terminó la frase
                linea[largo] = '\0';
                if (largo > 0) procesar_linea(linea);
                largo = 0;
            } else if (largo < MAX_LINEA - 1) {
                linea[largo++] = ch;
            } else {                             // Demasiado larga: basura
                largo = 0;
                frases_mal++;
            }
        }

        // 2) Mostrar información una vez por segundo
        int64_t t = ahora_ms();
        if (t - ultimo_reporte >= INTERVALO_MS) {
            ultimo_reporte = t;
            reportar(t - inicio);
        }
    }
}
