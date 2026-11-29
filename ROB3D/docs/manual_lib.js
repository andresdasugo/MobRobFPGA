// =====================================================================================
//  manual_lib.js - Utilidades para construir el manual .docx con la libreria "docx".
//  Uso: lo importa build_manual.js. No se ejecuta solo.
// =====================================================================================
const fs = require("fs");
const path = require("path");
const D = require("docx");
const {
  Paragraph, TextRun, HeadingLevel, AlignmentType, Table, TableRow, TableCell,
  WidthType, BorderStyle, ShadingType, ImageRun, PageBreak, LevelFormat,
} = D;

const FONT = "Calibri";
const MONO = "Consolas";
const CONTENT_W = 9360;           // ancho util (carta, margenes de 1") en DXA
const C = { ink: "191919", ink2: "555555", accent: "1F5FAD", head: "DBE9FA", code: "F3F4F6",
            note: "EAF2FC", warn: "FDF0CC", border: "B7C3D0" };

let figCount = 0;
let tabCount = 0;
const numberingConfigs = [];
let listCount = 0;

// ---------- texto con marcas simples: **negrita**, `codigo`, _cursiva_ ----------
function runs(text, base = {}) {
  const out = [];
  const parts = String(text).split(/(\*\*[^*]+\*\*|`[^`]+`|(?<![\w])_[^_\s][^_]*_(?![\w]))/g);
  for (const p of parts) {
    if (!p) continue;
    if (p.startsWith("**") && p.endsWith("**")) out.push(new TextRun({ text: p.slice(2, -2), bold: true, font: FONT, ...base }));
    else if (p.startsWith("`") && p.endsWith("`")) out.push(new TextRun({ text: p.slice(1, -1), font: MONO, size: 19, color: "8A2A0F", ...base, }));
    else if (p.length > 2 && p.startsWith("_") && p.endsWith("_")) out.push(new TextRun({ text: p.slice(1, -1), italics: true, font: FONT, ...base }));
    else out.push(new TextRun({ text: p, font: FONT, ...base }));
  }
  return out;
}

function P(text, opts = {}) {
  return new Paragraph({ children: runs(text, opts.run || {}), spacing: { after: 120, line: 276 },
    alignment: opts.align || AlignmentType.JUSTIFIED, ...(opts.para || {}) });
}
function H1(t) { return new Paragraph({ heading: HeadingLevel.HEADING_1, children: [new TextRun({ text: t })], pageBreakBefore: true }); }
function H2(t) { return new Paragraph({ heading: HeadingLevel.HEADING_2, children: [new TextRun({ text: t })] }); }
function H3(t) { return new Paragraph({ heading: HeadingLevel.HEADING_3, children: [new TextRun({ text: t })] }); }

function bullets(items, level = 0) {
  const out = [];
  for (const it of items) {
    if (Array.isArray(it)) { out.push(...bullets(it, level + 1)); continue; }
    out.push(new Paragraph({ children: runs(it), numbering: { reference: "bullets", level },
      spacing: { after: 60, line: 264 } }));
  }
  return out;
}

function numbered(items) {
  const ref = `num${++listCount}`;
  numberingConfigs.push({ reference: ref, levels: [
    { level: 0, format: LevelFormat.DECIMAL, text: "%1.", alignment: AlignmentType.LEFT,
      style: { paragraph: { indent: { left: 540, hanging: 360 } } } },
    { level: 1, format: LevelFormat.LOWER_LETTER, text: "%2)", alignment: AlignmentType.LEFT,
      style: { paragraph: { indent: { left: 1080, hanging: 360 } } } }] });
  const out = [];
  const add = (arr, level) => {
    for (const it of arr) {
      if (Array.isArray(it)) { add(it, level + 1); continue; }
      out.push(new Paragraph({ children: runs(it), numbering: { reference: ref, level },
        spacing: { after: 60, line: 264 } }));
    }
  };
  add(items, 0);
  return out;
}

function code(text) {
  const lines = String(text).replace(/\t/g, "    ").split("\n");
  return lines.map((ln, i) => new Paragraph({
    children: [new TextRun({ text: ln.length ? ln : " ", font: MONO, size: 17, color: C.ink })],
    shading: { type: ShadingType.CLEAR, color: "auto", fill: C.code },
    spacing: { before: i === 0 ? 80 : 0, after: i === lines.length - 1 ? 140 : 0, line: 240 },
    indent: { left: 120, right: 120 },
    border: i === 0 ? { top: { style: BorderStyle.SINGLE, size: 4, color: "D5D9DE", space: 4 } }
      : (i === lines.length - 1 ? { bottom: { style: BorderStyle.SINGLE, size: 4, color: "D5D9DE", space: 4 } } : undefined),
  }));
}

function note(text, kind = "note") {
  const fill = kind === "warn" ? C.warn : C.note;
  const col = kind === "warn" ? "C98A00" : "257DE0";
  const label = kind === "warn" ? "Atención: " : "Nota: ";
  return new Paragraph({
    children: [new TextRun({ text: label, bold: true, font: FONT }), ...runs(text)],
    shading: { type: ShadingType.CLEAR, color: "auto", fill },
    border: { left: { style: BorderStyle.SINGLE, size: 24, color: col, space: 8 } },
    indent: { left: 200, right: 120 }, spacing: { before: 100, after: 160, line: 264 },
  });
}

const thin = { style: BorderStyle.SINGLE, size: 4, color: C.border };
const cellBorders = { top: thin, bottom: thin, left: thin, right: thin };

function cell(text, w, header = false, opts = {}) {
  const paras = String(text).split("\n").map((t) => new Paragraph({
    children: runs(t, { size: opts.size || 18, bold: header || undefined }),
    spacing: { after: 20, line: 240 }, alignment: opts.align || AlignmentType.LEFT,
    keepNext: opts.keepNext || undefined, keepLines: true }));
  return new TableCell({ children: paras, width: { size: w, type: WidthType.DXA }, borders: cellBorders,
    shading: header ? { type: ShadingType.CLEAR, color: "auto", fill: C.head }
      : (opts.fill ? { type: ShadingType.CLEAR, color: "auto", fill: opts.fill } : undefined),
    margins: { top: 50, bottom: 50, left: 90, right: 90 } });
}

// widths: fracciones (se escalan al ancho util) o DXA
function table(headers, rows, widths, caption, opts = {}) {
  const tot = widths.reduce((a, b) => a + b, 0);
  const w = widths.map((x) => Math.round((x / tot) * CONTENT_W));
  w[w.length - 1] += CONTENT_W - w.reduce((a, b) => a + b, 0);
  // Las tablas cortas (<= 12 filas) se mantienen en una sola pagina (keepNext en cada fila
  // salvo la ultima); las largas se dividen y repiten la fila de encabezado.
  const keep = rows.length <= 12;
  const trs = [new TableRow({ tableHeader: true, cantSplit: true,
    children: headers.map((h, i) => cell(h, w[i], true, { ...opts, keepNext: true })) })];
  rows.forEach((r, ri) => trs.push(new TableRow({ cantSplit: true, children: r.map((c, i) =>
    cell(c, w[i], false, { ...opts, fill: ri % 2 === 1 ? "F7F9FB" : undefined,
      keepNext: keep && ri < rows.length - 1 })) })));
  const out = [];
  if (caption) {
    tabCount++;
    out.push(new Paragraph({ children: [new TextRun({ text: `Tabla ${tabCount}. `, bold: true, font: FONT, size: 19, color: C.ink2 }),
      new TextRun({ text: caption, font: FONT, size: 19, color: C.ink2 })], spacing: { before: 120, after: 60 }, keepNext: true }));
  }
  out.push(new Table({ width: { size: CONTENT_W, type: WidthType.DXA }, columnWidths: w, rows: trs }));
  out.push(new Paragraph({ children: [], spacing: { after: 100 } }));
  return out;
}

function pngSize(file) {
  const b = fs.readFileSync(file);
  return { w: b.readUInt32BE(16), h: b.readUInt32BE(20) };
}

function fig(file, caption, widthIn = 6.3) {
  const full = path.isAbsolute(file) ? file : path.join(__dirname, "figuras", file);
  const { w, h } = pngSize(full);
  const width = Math.round(widthIn * 96);
  const height = Math.round(width * h / w);
  figCount++;
  return [
    new Paragraph({ children: [new ImageRun({ type: "png", data: fs.readFileSync(full),
      transformation: { width, height }, altText: { title: caption, description: caption, name: path.basename(file) } })],
      alignment: AlignmentType.CENTER, spacing: { before: 120, after: 40 }, keepNext: true }),
    new Paragraph({ children: [new TextRun({ text: `Figura ${figCount}. `, bold: true, font: FONT, size: 19, color: C.ink2 }),
      new TextRun({ text: caption, font: FONT, size: 19, color: C.ink2, italics: true })],
      alignment: AlignmentType.CENTER, spacing: { after: 200 } }),
  ];
}

function pageBreak() { return new Paragraph({ children: [new PageBreak()] }); }

module.exports = { D, FONT, MONO, C, CONTENT_W, runs, P, H1, H2, H3, bullets, numbered, code, note, table,
  fig, pageBreak, numberingConfigs, counters: () => ({ figCount, tabCount }) };
