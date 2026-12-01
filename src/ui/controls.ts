export interface ControlButton {
  id: string;
  label: string;
  title: string;
  onClick(): void;
}

/** A row of buttons for the same actions as the keyboard shortcuts (and for touch screens). */
export class Controls {
  private readonly buttons = new Map<string, HTMLButtonElement>();

  constructor(root: HTMLElement, buttons: readonly ControlButton[]) {
    for (const spec of buttons) {
      const button = document.createElement('button');
      button.type = 'button';
      button.textContent = spec.label;
      button.title = spec.title;
      button.addEventListener('click', () => {
        spec.onClick();
        button.blur(); // keep keyboard shortcuts (Space) from re-clicking it
      });
      this.buttons.set(spec.id, button);
      root.append(button);
    }
  }

  setActive(id: string, active: boolean): void {
    this.buttons.get(id)?.classList.toggle('active', active);
  }
}
