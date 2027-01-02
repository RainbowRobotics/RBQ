import type { WebGLRenderer } from 'three';
import { GLView, type ExpoWebGLRenderingContext } from 'expo-gl';
import { File } from 'expo-file-system';
import { Platform } from 'react-native';

const MAX_W = 960;
let small: { ctx: ExpoWebGLRenderingContext; framebuffer: WebGLFramebuffer; rb: WebGLRenderbuffer; w: number; h: number } | null = null;

function shrink(ctx: ExpoWebGLRenderingContext) {
  const [W, H] = [ctx.drawingBufferWidth, ctx.drawingBufferHeight];
  if (Platform.OS !== 'android' || W <= MAX_W) return {};
  const [w, h] = [MAX_W, Math.round((H * MAX_W) / W) & ~1];
  if (small?.ctx !== ctx) small = { ctx, framebuffer: ctx.createFramebuffer()!, rb: ctx.createRenderbuffer()!, w: 0, h: 0 };
  ctx.bindFramebuffer(ctx.DRAW_FRAMEBUFFER, small.framebuffer);
  if (small.w !== w || small.h !== h) {
    ctx.bindRenderbuffer(ctx.RENDERBUFFER, small.rb);
    ctx.renderbufferStorage(ctx.RENDERBUFFER, ctx.RGBA8, w, h);
    ctx.framebufferRenderbuffer(ctx.DRAW_FRAMEBUFFER, ctx.COLOR_ATTACHMENT0, ctx.RENDERBUFFER, small.rb);
    ctx.bindRenderbuffer(ctx.RENDERBUFFER, null);
    Object.assign(small, { w, h });
  }
  ctx.bindFramebuffer(ctx.READ_FRAMEBUFFER, null);
  ctx.blitFramebuffer(0, 0, W, H, 0, 0, w, h, ctx.COLOR_BUFFER_BIT, ctx.LINEAR);
  ctx.bindFramebuffer(ctx.FRAMEBUFFER, null);
  ctx.endFrameEXP();
  return { framebuffer: small.framebuffer, rect: { x: 0, y: 0, width: w, height: h } };
}

export async function grabGl(gl: WebGLRenderer): Promise<string | null> {
  const ctx = gl.getContext() as unknown as ExpoWebGLRenderingContext;
  const snap = await GLView.takeSnapshotAsync(ctx, { format: 'jpeg', compress: 0.6, ...shrink(ctx) });
  if (typeof snap.uri !== 'string') return null;
  const f = new File(snap.uri);
  try {
    return await f.base64();
  } finally {
    try { f.delete(); } catch { }
  }
}
