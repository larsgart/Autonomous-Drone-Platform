// Buttons that fold the side panels away to give the 3D view their room.

class PanelToggle {
  /** `arrows` are the button's arrow when the panel is open and when it is folded. */
  constructor(button, panel, { label, arrows: [open, folded], arrowFirst }) {
    this.button = button;
    this.panel = panel;
    this.captions = [open, folded].map(arrow => arrowFirst ? `${arrow} ${label}` : `${label} ${arrow}`);
    button.setAttribute("aria-controls", panel.id);
    button.addEventListener("click", () => this.setFolded(!panel.hidden));
    this.setFolded(false);
  }

  setFolded(folded) {
    this.panel.hidden = folded;
    this.button.textContent = this.captions[Number(folded)];
    this.button.setAttribute("aria-expanded", !folded);
  }
}
