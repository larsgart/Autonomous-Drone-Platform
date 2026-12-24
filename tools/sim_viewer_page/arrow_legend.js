// Legend of the velocity arrows and the wind, with their live speeds.

class ArrowLegend {
  constructor(parent) {
    this.rows = VELOCITIES.map(series => ({
      ...this.#addRow(parent, series, sample => worldVelocity(sample, series.prefix)), prefix: series.prefix,
    }));
    this.windRow = this.#addRow(parent, { name: "Wind", color: "--ink" }, windVelocity);
  }

  #addRow(parent, series, velocityOf) {
    const element = addElement(parent, "div", "", "reading");
    const name = addElement(element, "span");
    addSeriesKey(name, series);
    name.append(series.name);
    return { element, velocityOf, speed: addElement(element, "span") };
  }

  load(recording) {
    for (const { element, prefix } of this.rows) element.hidden = !recording.hasVelocity(prefix);
    this.windRow.element.hidden = !recording.hasWind();
  }

  draw(sample) {
    for (const { element, velocityOf, speed } of [...this.rows, this.windRow]) {
      if (element.hidden) continue;
      speed.textContent = `${Math.hypot(...velocityOf(sample)).toFixed(2)} m/s`;
    }
  }
}
