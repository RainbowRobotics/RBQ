export type Offer = (sdp: string) => Promise<string>;
export async function answerOffer(data: unknown, offer: Offer) {
  if (!data || typeof data !== 'object' || !('id' in data) || !Number.isSafeInteger(data.id)
      || !('sdp' in data) || typeof data.sdp !== 'string' || !data.sdp.startsWith('v=0') || data.sdp.length > 128000) return;
  const id = data.id as number;
  try { return { id, sdp: await offer(data.sdp) }; }
  catch (e) { return { id, error: e instanceof Error ? e.message : String(e) }; }
}
