import * as THREE from 'three';
import type { V3 } from '../math';
import type { Tone } from './panels';

/**
 * Small text tags pinned to points in the scene, drawn as HTML over the canvas. Each frame: `begin`,
 * `show` the tags wanted this frame, then `end` hides the rest.
 */
export class ScreenLabels {
  private readonly tags = new Map<string, HTMLElement>();
  private readonly shown = new Set<string>();
  private readonly point = new THREE.Vector3();

  constructor(
    private readonly root: HTMLElement,
    private readonly camera: THREE.Camera,
  ) {}

  begin(): void {
    this.shown.clear();
  }

  show(id: string, text: string, at: V3, tone: Tone = 'normal'): void {
    const p = this.point.set(at[0], at[1], at[2]).project(this.camera);
    if (p.z > 1) return; // behind the camera
    let tag = this.tags.get(id);
    if (!tag) {
      tag = document.createElement('span');
      tag.className = 'tag';
      this.root.append(tag);
      this.tags.set(id, tag);
    }
    if (tag.textContent !== text) tag.textContent = text;
    if (tag.dataset.tone !== tone) tag.dataset.tone = tone;
    const x = ((p.x + 1) / 2) * this.root.clientWidth;
    const y = ((1 - p.y) / 2) * this.root.clientHeight;
    tag.style.transform = `translate(${x.toFixed(1)}px, ${y.toFixed(1)}px)`;
    tag.hidden = false;
    this.shown.add(id);
  }

  end(): void {
    for (const [id, tag] of this.tags) if (!this.shown.has(id)) tag.hidden = true;
  }
}
