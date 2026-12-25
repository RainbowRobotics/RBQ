import { describe, it, expect } from 'vitest';
import { readFileSync } from 'node:fs';
import { fileURLToPath } from 'node:url';
import ts from 'typescript';

const src = readFileSync(fileURLToPath(new URL('./Viewport.tsx', import.meta.url)), 'utf8');
const sf = ts.createSourceFile('Viewport.tsx', src, ts.ScriptTarget.Latest, true, ts.ScriptKind.TSX);

function find<T extends ts.Node>(pred: (n: ts.Node) => n is T): T[] {
  const out: T[] = [];
  const walk = (n: ts.Node) => { if (pred(n)) out.push(n); ts.forEachChild(n, walk); };
  walk(sf);
  return out;
}
function jsxOf(name: string): ts.JsxElement {
  const d = find(ts.isVariableDeclaration).find((v) => v.name.getText() === name);
  let e = d?.initializer;
  while (e && ts.isParenthesizedExpression(e)) e = e.expression;
  if (!e || !ts.isJsxElement(e)) throw new Error(`Viewport.tsx 에 const ${name} = (<View …>) 가 없다`);
  return e;
}
const attr = (el: ts.JsxElement, name: string) =>
  el.openingElement.attributes.properties.find((p) => ts.isJsxAttribute(p) && p.name.getText() === name)?.getText();
const kids = (el: ts.JsxElement) => el.children.filter((k) =>
  !(ts.isJsxText(k) && !k.text.trim()) && !(ts.isJsxExpression(k) && !k.expression));
const zIndexesIn = (n: ts.Node) => [...n.getText().matchAll(/zIndex:\s*(\d+)/g)].map((m) => Number(m[1]));

describe('Viewport 겹 구조 — 영상 위 표시가 카메라 밑에 깔리지 않게', () => {
  const body = jsxOf('body');
  const clipBox = jsxOf('clipBox');

  it('body(카메라·3D 묶음)는 평탄화 금지', () => {
    expect(attr(body, 'collapsable')).toBe('collapsable={false}');
  });

  it('clipBox 의 자식은 body 와 표시 층 둘뿐 — 표시는 표시 층 안에 넣는다', () => {
    const k = kids(clipBox);
    expect(k.map((x) => x.getText().slice(0, 60)), '표시를 clipBox 에 낱개로 붙이지 말고 styles.overlayLayer 안에 넣는다').toHaveLength(2);
    expect(k[0].getText()).toMatch(/\bbody\b/);
    const layer = k[1];
    expect(ts.isJsxElement(layer)).toBe(true);
    expect(attr(layer as ts.JsxElement, 'style')).toBe('style={styles.overlayLayer}');
    expect(attr(layer as ts.JsxElement, 'collapsable')).toBe('collapsable={false}');
    expect(attr(layer as ts.JsxElement, 'pointerEvents')).toBe('pointerEvents="box-none"');
  });

  it('표시 층 zIndex 가 body 안 zIndex 보다 크다', () => {
    const def = find(ts.isPropertyAssignment).find((p) => p.name.getText() === 'overlayLayer');
    expect(def, 'styles.overlayLayer 가 없다').toBeDefined();
    const layerZ = zIndexesIn(def!);
    expect(layerZ).toHaveLength(1);
    expect(layerZ[0]).toBeGreaterThan(Math.max(0, ...zIndexesIn(body)));
  });
});
