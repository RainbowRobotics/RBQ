export type Offer = (sdp: string) => Promise<string>;
export async function answerOffer(data: unknown, offer: Offer) {
  if (!data || typeof data !== 'object' || !('id' in data) || !Number.isSafeInteger(data.id)
      || !('sdp' in data) || typeof data.sdp !== 'string' || !data.sdp.startsWith('v=0') || data.sdp.length > 128000) return;
  const id = data.id as number;
  try { return { id, sdp: await offer(data.sdp) }; }
  catch (e) { return { id, error: e instanceof Error ? e.message : String(e) }; }
}

type Overlay = { box?: number[]; joints?: number[][]; approved?: boolean; missRemainingMs?: number };
function readOverlay(value: unknown): Overlay {
  if (!value || typeof value !== 'object' || !('box' in value)) return {};
  const { box } = value;
  if (!Array.isArray(box) || box.length !== 4 || !box.every(Number.isFinite) || box[2] <= box[0] || box[3] <= box[1]) return {};
  const points = 'joints' in value ? value.joints : undefined;
  const joints = Array.isArray(points) && points.length % 18 === 0 && points.every(
    p => Array.isArray(p) && p.length === 2 && p.every(Number.isFinite)) ? points : undefined;
  const missRemainingMs = 'missRemainingMs' in value && typeof value.missRemainingMs === 'number' && Number.isFinite(value.missRemainingMs)
    ? Math.max(0, Math.min(500, value.missRemainingMs)) : undefined;
  return { box, joints, missRemainingMs, approved: 'approved' in value && value.approved === true };
}
export type FrontState = { image: boolean; drag: boolean; label: string; color: string; overlay: Overlay };

export function displayFrontState(previous: FrontState | undefined, next: FrontState): FrontState {
  const old = previous?.overlay.box, box = next.overlay.box;
  if (!old || !box || previous?.drag || next.drag || previous?.image || next.image) return next;
  const dx = Math.min(0.004, (box[2] - box[0]) * 0.035);
  const dy = Math.min(0.004, (box[3] - box[1]) * 0.035);
  const displayed = box.map((v, i) => Math.abs(v - old[i]) <= (i % 2 ? dy : dx) ? old[i] : v);
  return { ...next, overlay: { ...next.overlay, box: displayed } };
}

export type FollowingViewProps = {
  offer: Offer; onHeight: (height: number) => void; front?: boolean; rawFront?: boolean;
  onFront?: () => void; onState?: (state: FrontState) => void;
};

export function handleFront(data: unknown, props: FollowingViewProps) {
  if (!data || typeof data !== 'object' || !('type' in data)) return false;
  if (data.type === 'open-front' && !props.front) { props.onFront?.(); return true; }
  if (data.type !== 'front' || !props.front) return false;
  if ('image' in data && typeof data.image === 'boolean' && 'drag' in data && typeof data.drag === 'boolean'
      && 'label' in data && typeof data.label === 'string' && 'color' in data && typeof data.color === 'string')
    props.onState?.({ image: data.image, drag: data.drag, label: data.label, color: data.color, overlay: readOverlay('overlay' in data ? data.overlay : undefined) });
  return true;
}

export function contentHeight(data: unknown): number | undefined {
  if (typeof data !== 'object' || !data || !('type' in data) || data.type !== 'height' || !('height' in data)) return;
  if (typeof data.height === 'number' && Number.isFinite(data.height) && data.height > 0) return data.height;
}
