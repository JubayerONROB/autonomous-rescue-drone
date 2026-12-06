// LiPo pack model: open-circuit voltage curve + internal resistance (Thevenin, no RC),
// coulomb counting, temperature derating, cell damage. Solves P = V*I with V = Voc - I*R.

const OCV = [
  [-0.05, 3.0], [0.0, 3.27], [0.05, 3.5], [0.1, 3.61], [0.2, 3.69], [0.3, 3.73], [0.4, 3.77],
  [0.5, 3.8], [0.6, 3.84], [0.7, 3.9], [0.8, 3.98], [0.9, 4.07], [1.0, 4.2],
];

export function ocvPerCell(soc) {
  if (soc <= OCV[0][0]) return OCV[0][1] + (soc - OCV[0][0]) * 12;
  for (let i = 1; i < OCV.length; i++) {
    if (soc <= OCV[i][0]) {
      const [s0, v0] = OCV[i - 1], [s1, v1] = OCV[i];
      return v0 + ((soc - s0) / (s1 - s0)) * (v1 - v0);
    }
  }
  return OCV[OCV.length - 1][1];
}

export class Battery {
  reset(params) {
    this.cells = params['battery.cells'];
    const temp = params['env.temperature'];
    this.tempCapFactor = temp < 25 ? Math.max(0.5, 1 - 0.012 * (25 - temp)) : 1;
    this.tempRFactor = temp < 20 ? 1 + 0.03 * (20 - temp) : 1;
    this.ratedAh = params['battery.capacity'] / 1000;
    this.damage = { capFactor: 1, rFactor: 1, dv: 0 };
    this.usedAh = this.ratedAh * (1 - params['battery.initial_soc'] / 100);
    this.voltage = this.cells * ocvPerCell(this.soc());
    this.current = 0;
    this.power = 0;
    this.brownout = false;
    this.params = params;
  }

  capacityAh() { return this.ratedAh * this.tempCapFactor * this.damage.capFactor; }
  soc() { return 1 - this.usedAh / this.capacityAh(); }
  resistance() { return (this.params['battery.internal_resistance'] / 1000) * this.tempRFactor * this.damage.rFactor; }
  openCircuit() { return this.cells * ocvPerCell(this.soc()) - this.damage.dv; }

  damageCell() {
    this.damage.capFactor *= 0.72;
    this.damage.rFactor *= 2.4;
    this.damage.dv += 0.35;
  }

  step(power, dt) {
    const Voc = this.openCircuit();
    const R = this.resistance();
    const disc = Voc * Voc - 4 * R * power;
    let I;
    if (disc < 0 || Voc <= 0) { I = Voc / (2 * R); this.brownout = true; }
    else { I = (Voc - Math.sqrt(disc)) / (2 * R); this.brownout = false; }
    this.current = I;
    this.voltage = Math.max(0, Voc - I * R);
    this.power = this.voltage * I;
    if (this.voltage / this.cells < 2.9) this.brownout = true;
    this.usedAh += (I * dt) / 3600;
  }

  /** Remaining energy in Wh down to 0% SoC (approx, nominal voltage). */
  remainingWh() {
    return Math.max(0, this.soc()) * this.capacityAh() * this.cells * 3.7;
  }
}
