// The flight's events in one row. The current one stays in the centre: the row
// slides along as time passes, and the line to the next event fills up.

class EventTimeline {
  constructor(list, onSeek) {
    this.list = list;
    this.onSeek = onSeek;
    this.items = [];
    new ResizeObserver(() => this.#center("instant")).observe(list);
  }

  load(recording) {
    this.recording = recording;
    this.events = recording.events;
    this.current = -1;
    this.list.replaceChildren();
    this.items = [];
    this.#addNewItems();
    this.#center("instant");
  }

  /** A live flight gains events while it is shown. */
  #addNewItems() {
    for (const { t, label } of this.events.slice(this.items.length)) {
      const item = addElement(this.list, "li");
      const button = addElement(item, "button");
      addElement(button, "span", `${t.toFixed(1)} s`, "event-time");
      button.append(label);
      button.addEventListener("click", () => this.onSeek(t));
      this.items.push(item);
    }
  }

  draw(time) {
    this.#addNewItems();
    const current = this.events.findLastIndex(({ t }) => t <= time + 1e-6);
    this.items[current]?.style.setProperty("--progress", `${100 * this.#progress(current, time)}%`);
    if (current === this.current) return;
    this.current = current;
    this.items.forEach((item, i) => {
      item.className = i < current ? "past" : "";
      item.toggleAttribute("aria-current", i === current);
    });
    this.#center(matchMedia("(prefers-reduced-motion: reduce)").matches ? "instant" : "smooth");
  }

  /** Share of the way from event `index` to the next one. */
  #progress(index, time) {
    const start = this.events[index].t;
    const end = this.events[index + 1]?.t ?? this.recording.duration;
    return end > start ? clamp((time - start) / (end - start), 0, 1) : 1;
  }

  #center(behavior) {
    const button = this.items[Math.max(this.current, 0)]?.firstChild;
    if (!button) return;
    const middle = button.offsetLeft + button.offsetWidth / 2;
    this.list.scrollTo({ left: middle - this.list.clientWidth / 2, behavior });
  }
}
