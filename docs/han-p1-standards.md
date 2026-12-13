# P1/HAN port by country

Most European smart electricity meters have a local port for the customer,
called the **P1 port**, **HAN port** (Home Area Network), **H1** or
*customer interface* (Kundenschnittstelle, TIC, CII). The name doesn't tell you
what the port speaks. In practice there are three families:

| Family | Connector | Electrical | Data | Countries (main use) |
| ------ | --------- | ---------- | ---- | -------------------- |
| **DSMR P1** (ASCII) | RJ12 (6P6C) | 5 V open collector, inverted, 115200 8N1, power from the meter | Text telegrams (IEC 62056-21 mode D style) with OBIS codes and CRC16 | Netherlands, Belgium, Sweden, Finland, Hungary, Luxembourg (encrypted), parts of Switzerland and Denmark |
| **M-Bus HAN** (binary) | RJ45 or RJ12 | Wired M-Bus (EN 13757-2), 2400 baud | DLMS/COSEM push messages in HDLC or M-Bus frames, often AES-128-GCM encrypted | Norway, Austria, Denmark (Kamstrup), some Swedish grid companies |
| **Other national ports** | Screw terminals, IR window, radio | Varies | TIC (France), SML (Germany), Zigbee (UK) | France, Germany, UK, Italy |

!> This node reads the **DSMR P1 ASCII** family only, unencrypted. It doesn't
decode DLMS/COSEM binary messages, doesn't decrypt telegrams, and has no
M-Bus receiver. Check the [compatibility table](#compatibility-with-this-node)
before you buy or build hardware.

## DSMR: the reference P1 standard

DSMR (Dutch Smart Meter Requirements) is published by Netbeheer Nederland.
Its *P1 Companion Standard* defines the P1 port, and most other ASCII P1 ports
are built on it.

| DSMR version | Speed and format | Telegram interval | CRC | Power from port | Notes |
| ------------ | ---------------- | ----------------- | --- | --------------- | ----- |
| 2.2 | 9600 baud, 7E1 | 10 s | No | No | Gas value on two lines |
| 3.0 | 9600 baud, 7E1 | 10 s | No | No | |
| 4.0 – 4.2.2 | 115200 baud, 8N1 | 10 s | CRC16 | No (data request must be driven by the reader) | |
| 5.0 – 5.0.2 | 115200 baud, 8N1 | **1 s** | CRC16 | **5 V, 250 mA** | Basis for Belgian, Swedish, Finnish, Hungarian and Luxembourg profiles |

Some sources give DSMR 2.2 as 7N1. If a 2.2 meter shows garbled text at 7E1,
try 7N1.

### Connector (RJ12, DSMR 5.0.2)

| Pin | Signal | Direction | Notes |
| :-: | ------ | --------- | ----- |
| 1 | +5 V | Meter → reader | Up to 250 mA (DSMR 5 and profiles based on it) |
| 2 | Data request | Reader → meter | Pull to 4–5.5 V to make the meter send; leave open to stop it |
| 3 | Data GND | | |
| 4 | — | | Not connected |
| 5 | Data | Meter → reader | Open collector, **inverted** logic; the reader needs a pull-up |
| 6 | Power GND | | |

### Telegram

```
/ISK5\2M550E-1012                        header: manufacturer + identification
                                         (empty line)
1-0:1.8.1(001581.123*kWh)                OBIS code(value*unit)
1-0:1.7.0(00.193*kW)
0-1:24.2.1(101209112500W)(12785.123*m3)  M-Bus device (gas) with time stamp
!EF2F                                    end, CRC16/ARC of everything from / to !
```

### Common OBIS codes

| OBIS | Meaning | Unit |
| ---- | ------- | ---- |
| `0-0:1.0.0` | Date and time (YYMMDDhhmmssX, X = W winter / S summer) | |
| `0-0:96.1.0` / `96.1.1` | Meter identifier | |
| `1-0:1.8.0` | Active energy import, total | kWh |
| `1-0:1.8.1` / `1.8.2` | Import, tariff 1 / 2 (NL: 1 = low, 2 = normal; BE: 1 = day, 2 = night) | kWh |
| `1-0:2.8.0` (`.1` / `.2`) | Active energy export | kWh |
| `1-0:3.8.0` / `4.8.0` | Reactive energy import / export | kvarh |
| `1-0:1.7.0` / `2.7.0` | Active power import / export | kW |
| `1-0:21.7.0`, `41.7.0`, `61.7.0` | Active power import L1, L2, L3 | kW |
| `1-0:22.7.0`, `42.7.0`, `62.7.0` | Active power export L1, L2, L3 | kW |
| `1-0:32.7.0`, `52.7.0`, `72.7.0` | Voltage L1, L2, L3 | V |
| `1-0:31.7.0`, `51.7.0`, `71.7.0` | Current L1, L2, L3 | A |
| `0-0:96.14.0` | Active tariff | |
| `1-0:1.4.0` | Current average demand, 15 min (Belgium) | kW |
| `1-0:1.6.0` | Highest 15-minute demand this month (Belgium) | kW |
| `0-n:24.2.1` | Gas, water or heat meter reading on M-Bus channel *n* | m³ / GJ |

## Countries

### Netherlands

- **Standard:** DSMR. Meters installed since about 2014 follow DSMR 4, newer
  ones DSMR 5 (one telegram per second, power from the port).
- **Activation:** The port is always on. No request is needed.
- **Encryption:** None.
- **Special:** Older meters report energy only per tariff (`1.8.1`, `1.8.2`).
  Gas and water meters connected over wireless M-Bus appear as `0-1:24.2.1` and
  so on.

### Belgium

- **Standard:** e-MUCS P1 (Fluvius in Flanders; also used by ORES and Sibelga),
  based on DSMR 5.0.2: RJ12, 115200 8N1, one telegram per second, 5 V / 250 mA.
- **Activation:** The port is off by default. In Flanders, open it in the
  Fluvius customer portal (*Poortbeheer* → *Poort open*).
- **Encryption:** None.
- **Special:** Tariff 1 is **day** and tariff 2 is **night**, the opposite of the
  Dutch use. For the capacity tariff the meter adds `1-0:1.4.0` (current
  15-minute average demand), `1-0:1.6.0` (this month's peak, with a time stamp)
  and `0-0:98.1.0` (peaks of earlier months).

### Luxembourg

- **Standard:** "Smarty" meters (Sagemcom T210-D) with a DSMR 5 style P1 port.
- **Activation:** Ask Creos for the P1 key.
- **Encryption:** **Yes.** The telegram is encrypted with AES-128-GCM (DLMS
  security suite 0). Each meter has its own 16-byte key (32 hex characters),
  which you get from Creos.

### Sweden

- **Standard:** Energiföretagen's *Branschrekommendation för lokalt
  kundgränssnitt för elmätare* (the HAN-P1 recommendation), built on DSMR 5.0.2.
  RJ12, 115200 8N1, 5 V / 250 mA, data request tied high. The telegram interval
  varies by meter (1–10 s).
- **Activation:** Ask your grid company. Most do it through their web portal or
  a form.
- **Encryption:** None.
- **Special:** Some grid companies (notably those with Aidon or Kamstrup
  meters) also offer the Norwegian **HAN-NVE** M-Bus format on an RJ45 socket,
  or let you choose the format when you activate the port. RJ12 usually means
  P1, RJ45 usually means M-Bus. Choose **P1** for this node.
- **Meters:** see [Supported meters](README.md#supported-meters) for meters
  tested with this node and meters reported to work by other P1 projects.
- **Binary format on RJ12:** some Aidon meters (6442SE, 653X, for example at
  Tekniska Verken) send binary DLMS/COSEM in HDLC frames on the RJ12 port,
  following version 1.2 of the recommendation, instead of ASCII telegrams.
  The node does not read this format. It recognises it, and the HAN P1 Parser
  page says so. Ask the grid company to switch the port to ASCII P1.
- **Look-alike meter with M-Bus:** the KAIFA MA304H4**D** has an M-Bus port,
  unlike the MA304H4**E**, which has P1. M-Bus has about **27 V on pin 1**
  instead of 5 V. **Never connect this node to it:** pin 1 feeds the board's
  +5 V rail directly and will damage it.

### Finland

- **Standard:** HAN port by national recommendation (Sesko), ASCII format on
  RJ12. Aidon meters use the same profile as the Swedish recommendation
  (IEC 62056-21 mode D style ASCII). Second-generation meters are being
  installed from 2023 onwards.
- **Activation:** Through the grid company (Caruna, Elenia, Helen and others).
  Aidon ports are turned on from the head-end system.
- **Encryption:** None.
- **Special:** Aidon ports have overcurrent protection (about 280 mA) that
  switches the port off and retries ("hiccup" mode) when a reader draws too
  much current. A large capacitor on the reader's 5 V input can trip it at
  power-up: don't fit the optional C6 on this board unless it is needed. From
  revision D, the current limit (U4) keeps the board below the port's limit, see
  [Current limit and slow start](hardware.md#current-limit-and-slow-start-rev-d).

### Norway

- **Standard:** NVE / NEK **HAN** port: wired **M-Bus**, 2400 baud, 8E1, on an
  RJ45 socket (pins 1 and 2). Data is DLMS/COSEM pushed as binary frames
  (IEC 62056-7-5).
- **Push lists (vary by meter):**

  | Meter | List 1 (power) | List 2 (power, voltage, current) | List 3 (adds energy) |
  | ----- | -------------- | -------------------------------- | -------------------- |
  | Kaifa | every 2 s | every 10 s | every hour |
  | Aidon | every 2.5 s | every 10 s | every hour |
  | Kamstrup | — | every 10 s | every hour |

- **Activation:** Ask your grid company.
- **Encryption:** None.
- **Special:** M-Bus doesn't provide enough power for a WiFi reader. Readers
  need a separate supply or a module with a buffer capacitor.

### Denmark

- **Standard:** Kamstrup OMNIPOWER meters with a HAN module (DLMS/COSEM over
  HDLC), plus Aidon and other meters with P1-style ports at some grid companies.
- **Activation:** Ask your grid company (for example Radius, Cerius, N1,
  Trefor) to open the HAN port, and ask for the keys at the same time.
- **Encryption:** **Yes.** Danish rules (BEK nr. 75 of 2019) require the data
  to be encrypted with an open standard, and the customer must be able to get
  the key from the grid company. Kamstrup meters usually use separate
  encryption and authentication keys.
- **Special:** Older meters may need a firmware update by the grid company
  before the port works.

### Austria

- **Standard:** Customer interface ("Kundenschnittstelle") defined by
  Oesterreichs Energie, usually wired **M-Bus** at 2400 baud on RJ12 (Kaifa
  MA309, Sagemcom, Landis+Gyr E450 and others), with DLMS/COSEM messages
  about every 5 s.
- **Activation:** Through the grid operator's customer portal or by email
  (for example Netz NÖ, Salzburg Netz, Wiener Netze, Energienetze Steiermark).
- **Encryption:** **Yes**, AES-128-GCM with a customer key from the grid
  operator.
- **Special:** Needs an M-Bus to UART converter. Some operators label the port
  P1 even though it is M-Bus.

### Switzerland

- **Standard:** Differs between utilities. Many use Landis+Gyr E450 meters with
  the *Customer Information Interface* (CII), unidirectional M-Bus/DLMS. Some
  utilities (for example ewb Bern) offer a DSMR 5.0.2 P1 port: 115200 baud,
  1 s interval, 250 mA.
- **Activation:** Ask your utility.
- **Encryption:** Depends on the utility. Some encrypt, others don't (for
  example Romande Energie reportedly doesn't).

### Hungary

- **Standard:** P1 port based on DSMR 5 with extra values such as reactive
  energy (E.ON Hungary specification, 2023). RJ12, 115200 8N1. Meters include
  Sagemcom, Holley and Sanxing.
- **Activation:** Ask the grid company (E.ON, MVM, ...).
- **Encryption:** None.
- **Special:** Some E.ON Hungary meters send a **CRC that doesn't follow the
  DSMR algorithm**. Some Holley meters from MVM may need a firmware update.
  Telegrams can be long.

### Lithuania, Estonia and other countries

Several other countries (for example Lithuania and Estonia) install meters
with P1 or HAN ports, but no public specification could be confirmed for this
page. Ask your grid company for the port type (ASCII P1 or M-Bus/DLMS) and
whether the data is encrypted.

### Germany

- **Standard:** No P1 port. *Moderne Messeinrichtungen* have an optical
  infrared interface (IEC 62056-21 / DIN EN 62056-21) that sends **SML**
  (binary), usually 9600 8N1. Basic values (energy) are sent freely. Extended
  values (power) need a PIN from the metering operator. *Intelligente
  Messsysteme* (with a Smart Meter Gateway) expose data over the gateway's HAN
  Ethernet interface (CLS).
- **Needs:** An IR read head and an SML parser.

### France

- **Standard:** Linky meters have the **TIC** (Télé-Information Client) on
  screw terminals I1, I2 (data) and A (power). 7E1, either **historical mode**
  at 1200 baud (default) or **standard mode** at 9600 baud with more data.
  ASCII labels, not OBIS.
- **Activation:** Always on. Ask your supplier to switch to standard mode.

### United Kingdom

- **Standard:** SMETS1/SMETS2 meters have no wired customer port. Data is sent
  over **Zigbee Smart Energy** to the in-home display and to a Consumer Access
  Device (CAD) paired through the DCC.

### Italy and Spain

- **Italy:** Second-generation meters (Open Meter 2G) send customer data over
  power line communication (**Chain 2**) to a paired in-home device. No P1 port.
- **Spain:** No standard customer port. Some meters have an optical interface
  for DLMS readout.

## Compatibility with this node

| Country / port | Works? | What to do |
| -------------- | ------ | ---------- |
| Netherlands DSMR 5 | **Yes** | Default settings |
| Netherlands DSMR 4 | **Yes**, but power is needed | The meter doesn't supply 5 V. Power the board separately. Pin 2 is tied to 5 V on the board |
| Netherlands DSMR 2.2 / 3 | **Probably** | Set `"baudrate": 9600, "bits": 7, "parity": "E"` in the [parser configuration](p1-parser.md). Needs a separate power supply. Not tested |
| Belgium e-MUCS | **Yes** | Open the port in the Fluvius portal. Remember that tariff 1 is day. Peak values (`1.4.0`, `1.6.0`) can be added as items |
| Sweden HAN-P1 (RJ12) | **Yes** | Tested with Sagemcom T211 (Ellevio) |
| Sweden HAN-NVE (RJ45, M-Bus) | No | Ask the grid company to switch the port to P1 |
| Finland | **Yes** (expected) | ASCII P1 on RJ12. Keep the board's current draw well under 250 mA. Not tested |
| Hungary | **Partly** | Works if the meter sends a correct DSMR CRC. Meters with the non-standard CRC are dropped as CRC errors |
| Luxembourg | No | Telegrams are encrypted; decryption is not implemented |
| Switzerland, DSMR P1 utilities | **Yes** (expected) | If the utility doesn't encrypt |
| Switzerland CII / Austria / Norway / Denmark | No | M-Bus and/or DLMS binary and/or encrypted |
| Germany, France, UK, Italy, Spain | No | Different interface |

## Sources

Official specifications and the main references used for this page. Grid
companies change their procedures, so check with your own grid company.

- Netbeheer Nederland: [DSMR 5.0.2 P1 Companion Standard](https://www.netbeheernederland.nl/sites/default/files/2024-02/dsmr_5.0.2_p1_companion_standard.pdf), [DSMR 4.2.2 P1](https://www.netbeheernederland.nl/sites/default/files/2024-02/dsmr_v4.2.2_final_p1.pdf)
- Fluvius: [e-MUCS P1 v2.1](https://partner.fluvius.be/sites/fluvius/files/2025-09/digital-metering-system-emucs-p1-v2-1.pdf), [use of month peaks](https://partner.fluvius.be/sites/fluvius/files/2025-11/usage-of-maximum-demands-month-peaks.pdf), [user ports specification](https://fluvius.be/sites/fluvius/files/2020-03/1901-fluvius-technical-specification-user-ports-digital-meter.pdf)
- Energiföretagen: [Branschrekommendation lokalt gränssnitt](https://www.energiforetagen.se/globalassets/medlemsportalen-oppet/branschrekommendation-lokalt-granssnitt-v1_3.pdf)
- Aidon: [RJ12 HAN interface](https://www.skekraft.se/wp-content/uploads/2021/03/Aidon_Feature_Description_RJ12_HAN_Interface_EN.pdf), [RJ45 HAN interface](https://aidon.com/wp-content/uploads/2023/06/AIDONFD_RJ45_HAN_Interface_EN.pdf)
- NEK (Norway): [Kaifa HAN description](https://www.nek.no/wp-content/uploads/2018/11/Kaifa-KFM_001.pdf), [Aidon HAN description](https://www.nek.no/wp-content/uploads/2019/02/Aidon-HAN-Interface-Description-v11A-ID-34331.pdf), [AMS HAN port guide](https://www.nek.no/wp-content/uploads/2018/10/AMS-HAN-Port-Smart-Hus-og-Smart-Bygg-Gj%C3%B8r-det-selv-og-Pilotprosjekter-ver-1.16.pdf)
- Oesterreichs Energie: [Konzept Kundenschnittstelle](https://oesterreichsenergie.at/fileadmin/user_upload/Smart_Meter-Plattform/20200201_Konzept_Kundenschnittstelle_SM.pdf); Netz NÖ: [Kundenschnittstelle](https://www.netz-noe.at/Download-(1)/Smart-Meter/218_9_SmartMeter_Kundenschnittstelle_lektoriert_14.aspx); Salzburg Netz: [technische Beschreibung](https://www.salzburgnetz.at/content/dam/salzburgnetz/dokumente/stromnetz/Technische-Beschreibung-Kundenschnittstelle.pdf)
- ewb (Bern): [DSMR P1 Schnittstelle](https://www.ewb.ch/media/docs/pdf/diverses/Dokumentation_DSMR_P1_Schnittstelle.pdf)
- E.ON Hungary: [P1 port interface](https://www.eon.hu/content/dam/eon/eon-hungary/documents/Lakossagi/aram/muszaki-ugyek/p1_port%20felhaszn_interfesz_taj_%2020230210.pdf)
- Easee: [Danish HAN encryption](https://support.easee.com/hc/en-gb/articles/9449068698001-My-HAN-meter-has-encrypted-output-How-can-I-connect-it-to-the-Equalizer), [HAN vs P1](https://support.easee.com/hc/en-gb/articles/4423223916433)
- Enedis: [Linky TIC specification](https://www.enedis.fr/media/2035/download)
- ESPHome: [DSMR component](https://esphome.io/components/sensor/dsmr/) (Luxembourg decryption, Hungarian CRC)

[filename](./bottom-copyright.md ':include')
