# RC Controller Schematic Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Produce a complete, build-ready schematic reference document for an ESP32-based RC transmitter controller.

**Architecture:** Single Markdown document with wire-by-wire connection tables, passive component bill-of-materials, power distribution diagram, and assembly notes. No code, no PCB layout — hardware wiring reference only.

**Tech Stack:** Markdown, ASCII diagrams

**Spec:** `docs/superpowers/specs/2026-11-21-rc-controller-schematic-design.md`

## Global Constraints

- ESP32-DevKitC 38-pin variant (ESP32-WROOM-32 module)
- GPIO6–11 must NOT be used (internal flash)
- GPIO34–39 are input-only (ADC use only)
- NRF24L01 on 3.3V only (max 3.6V)
- GPIO12 must be LOW at boot (10kΩ pull-down required)
- GPIO15 must be LOW at boot (10kΩ pull-down required)
- All analog reads on ADC1 (avoid ADC2/WiFi conflict)
- Button wiring: active-LOW with 10kΩ pull-ups to 3.3V

## Review Focus

- NRF24L01 power supply noise: 10µF + 100nF decoupling caps must be called out explicitly near the module
- Boot strapping pins (GPIO0, GPIO2, GPIO12, GPIO15): any misuse causes boot failure — pin assignments must note boot-safe behavior
- GPIO current limits: buzzer must be transistor-driven, not GPIO-direct; LED needs current-limiting resistor
- OLED I2C pull-ups: if the OLED module lacks onboard pull-ups, the schematic must supply 4.7kΩ; noted as conditional
- 3.3V rail current budget: NRF24L01 TX peak (115mA) + OLED (15mA) + peripherals ≈ 148mA — must be confirmed within supply module rating

---

### Task 1: Write the schematic reference document

**Files:**
- Create: `rc-controller-schematic.md` (in repo root or `docs/` per user preference)

**Interfaces:**
- Consumes: spec at `docs/superpowers/specs/2026-11-21-rc-controller-schematic-design.md`
- Produces: standalone Markdown document, human-readable wiring reference

- [ ] **Step 1: Write document header and component overview**

Include: project title, purpose, component list table with quantities.

- [ ] **Step 2: Write ESP32-DevKitC pin assignment table**

Full table: GPIO number | Pin label | Connected to | Notes. Cover all 23 used pins plus reserved/avoid pins.

- [ ] **Step 3: Write per-component wiring sections**

One subsection per component group:
1. Power supply and rails
2. Joystick modules (×2)
3. Potentiometers (×2)
4. Push buttons (×6)
5. OLED display
6. NRF24L01 transceiver
7. Power LED
8. Buzzer (with transistor circuit)

Each subsection: pin-by-pin table + inline notes on passives.

- [ ] **Step 4: Write passive components bill of materials**

Table: Reference | Value | Qty | Placement | Purpose

Covers all capacitors, resistors, transistor, diode.

- [ ] **Step 5: Write power distribution section**

ASCII block diagram of 3.3V and 5V rail distribution. Current budget table.

- [ ] **Step 6: Write assembly notes and boot safety section**

Notes on strapping pins, boot sequence, NRF24L01 decoupling placement, buzzer transistor circuit, conditional OLED pull-ups.

- [ ] **Step 7: Verify completeness**

Check: every component in the spec has a wiring section. Every passive in the spec appears in the BOM. All 23 GPIO/ADC assignments are in the pin table.
