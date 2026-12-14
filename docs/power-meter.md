# Power meter page

Open **Power Meter** from the main menu (`/power`). The page works without an
internet connection: everything it needs is served by the node.

?> To see readings from a real meter without a node of your own, open the
[live demo](https://demo.vscp.org/power.html ':target=_blank'). It shows the
data of a node on a Swedish meter, received through MQTT. See
[Live demo](README.md#live-demo).

## Summary tiles

| Tile | Shows |
| ---- | ----- |
| Power import / export | Active power right now, kW |
| This hour | Energy imported this hour, kWh (export below it) |
| This month | Energy imported this month, kWh (export below it) |
| This year | Energy imported this year, kWh (export below it) |
| Energy import total | The meter's import register, kWh (export register below it) |

Export lines and bars only appear once the meter has reported exported
energy, so a meter without solar panels shows import only.

## Energy per hour

Import (green) and export (orange) for the last 24 hours. Lighter bars are
hours the node did not see completely. Hover over a bar to see its values.

The node works this out from changes in the meter's cumulative import and
export registers and keeps the last 24 hours in memory, so the chart is full
when the page opens. The hourly history is lost when the node restarts.

## Energy per month and year

Pick a year to see its twelve months. The table lists every stored year with
import, export, net (import minus export) and how many months have data. A
`*` marks a year with missing or partial months.

For each month the node stores the meter register at the first and latest
reading of the month. Usage is the difference, so energy used while the node
was off is still counted, as long as the node was running at the start and
end of the month. Otherwise the month is marked partial.

- Ten years are kept in the node's flash and survive restarts.
- The latest reading is written at most every 6 hours, and at every new
  month (about 4 flash writes a day).
- A meter reset or replacement is detected; usage before and after it is
  added up and the month is marked partial.

## Time

Hours, months and years need the correct time. The node gets it from
`pool.ntp.org`. Without internet it uses the meter's own time stamp
(`0-0:1.0.0`) instead.

Months start at local midnight. The time zone is set by `DEFAULT_TIMEZONE` in
`firmware/main/main.h` (default Swedish time, `CET-1CEST,M3.5.0,M10.5.0/3`).

## Readings and gauges

Below the history all 26 readings are shown, grouped as in the table below.
Switch between **Gauges** and **Charts** (last five minutes). Gauge scales
grow when a reading goes above the displayed range.

| Group | OBIS codes | Unit |
| ----- | ---------- | ---- |
| Active power | 1.7.0, 2.7.0 | kW |
| Reactive power | 3.7.0, 4.7.0 | kvar |
| Active power import by phase | 21.7.0, 41.7.0, 61.7.0 | kW |
| Active power export by phase | 22.7.0, 42.7.0, 62.7.0 | kW |
| Reactive power import by phase | 23.7.0, 43.7.0, 63.7.0 | kvar |
| Reactive power export by phase | 24.7.0, 44.7.0, 64.7.0 | kvar |
| Current by phase | 31.7.0, 51.7.0, 71.7.0 | A |
| Voltage by phase | 32.7.0, 52.7.0, 72.7.0 | V |
| Cumulative active energy | 1.8.0, 2.8.0 | kWh |
| Cumulative reactive energy | 3.8.0, 4.8.0 | kvarh |

All OBIS codes start with `1-0:`. The page shows these readings whatever the
[parser configuration](p1-parser.md) says; the configuration only controls
VSCP events.

[filename](./bottom-copyright.md ':include')
