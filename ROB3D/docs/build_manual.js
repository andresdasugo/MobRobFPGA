// =====================================================================================
//  build_manual.js - Genera Manual_Software_ROB3D.docx
//  Uso (desde ROB3D/docs):  python make_figures.py   (una vez)   y luego   node build_manual.js
// =====================================================================================
const fs = require("fs");
const path = require("path");
const L = require("./manual_lib");
const { D, FONT, C } = L;
const {
  Document, Packer, Paragraph, TextRun, AlignmentType, LevelFormat, TableOfContents, Header, Footer,
  PageNumber, BorderStyle, TabStopType,
} = D;

// Las funciones de contenido devuelven arreglos que pueden contener otros arreglos
// (vinetas, bloques de codigo, tablas, figuras): se aplanan aqui.
const body = [
  ...require("./content_1")(),
  ...require("./content_2")(),
  ...require("./content_3")(),
].flat(Infinity);

// ------------------------------- portada -------------------------------------------
const cover = [
  new Paragraph({ children: [], spacing: { before: 2200 } }),
  new Paragraph({ children: [new TextRun({ text: "MobRobFPGA  ·  ROB3D", font: FONT, size: 26, color: C.accent, bold: true })],
    alignment: AlignmentType.LEFT, spacing: { after: 200 } }),
  new Paragraph({ children: [new TextRun({ text: "Manual de software del robot móvil ROB3D", font: FONT, size: 56, bold: true, color: C.ink })],
    spacing: { after: 240 }, border: { bottom: { style: BorderStyle.SINGLE, size: 12, color: C.accent, space: 8 } } }),
  new Paragraph({ children: [new TextRun({ text: "Firmware v2.0 para FPGA DE0-Nano con procesador Nios II y FreeRTOS: sensores, actuadores, cinco controladores de pose comparables, registro de datos, herramientas de análisis y simulador.",
    font: FONT, size: 26, color: C.ink2 })], spacing: { after: 1600 } }),
  new Paragraph({ children: [new TextRun({ text: "Contenido", font: FONT, size: 22, bold: true, color: C.ink })], spacing: { after: 80 } }),
  ...[
    "Conceptos básicos para quien empieza desde cero",
    "Hardware, herramientas y puesta en marcha paso a paso",
    "Arquitectura del software y descripción de cada archivo",
    "Sensores, actuadores, odometría y control de bajo nivel",
    "Controladores PID, Lyapunov, polar, modos deslizantes y difuso",
    "Comandos, registro de datos, métricas y protocolo experimental",
    "Calibración, solución de problemas, extensión y simulador",
  ].map((t) => new Paragraph({ children: [new TextRun({ text: "·  " + t, font: FONT, size: 22, color: C.ink2 })], spacing: { after: 40 } })),
  new Paragraph({ children: [], spacing: { before: 1400 } }),
  new Paragraph({ children: [new TextRun({ text: "Universidad Pedagógica y Tecnológica de Colombia (UPTC) · Grupo GIRA", font: FONT, size: 20, color: C.ink2 })] }),
  new Paragraph({ children: [new TextRun({ text: "Versión del documento 2.0 · noviembre de 2026", font: FONT, size: 20, color: C.ink2 })] }),
];

const toc = [
  new Paragraph({ children: [new TextRun({ text: "Índice", font: FONT, size: 36, bold: true, color: C.accent })], pageBreakBefore: true, spacing: { after: 200 } }),
  new TableOfContents("Índice", { hyperlink: true, headingStyleRange: "1-2" }),
  new Paragraph({ children: [new TextRun({ text: "Si el índice aparece vacío, en Word haga clic derecho sobre él y elija \"Actualizar campos\".", font: FONT, size: 18, italics: true, color: C.ink2 })], spacing: { before: 200 } }),
];

const doc = new Document({
  creator: "MobRobFPGA",
  title: "Manual de software ROB3D",
  description: "Manual del firmware v2.0 del robot ROB3D",
  features: { updateFields: true },
  styles: {
    default: { document: { run: { font: FONT, size: 22, color: C.ink } } },
    paragraphStyles: [
      { id: "Heading1", name: "Heading 1", basedOn: "Normal", next: "Normal", quickFormat: true,
        run: { size: 34, bold: true, font: FONT, color: C.accent },
        paragraph: { spacing: { before: 120, after: 220 }, keepNext: true, outlineLevel: 0,
          border: { bottom: { style: BorderStyle.SINGLE, size: 8, color: "C9D6E6", space: 6 } } } },
      { id: "Heading2", name: "Heading 2", basedOn: "Normal", next: "Normal", quickFormat: true,
        run: { size: 27, bold: true, font: FONT, color: C.ink },
        paragraph: { spacing: { before: 300, after: 120 }, keepNext: true, outlineLevel: 1 } },
      { id: "Heading3", name: "Heading 3", basedOn: "Normal", next: "Normal", quickFormat: true,
        run: { size: 23, bold: true, font: FONT, color: C.accent },
        paragraph: { spacing: { before: 200, after: 80 }, keepNext: true, outlineLevel: 2 } },
    ],
  },
  numbering: {
    config: [
      { reference: "bullets", levels: [
        { level: 0, format: LevelFormat.BULLET, text: "•", alignment: AlignmentType.LEFT,
          style: { paragraph: { indent: { left: 540, hanging: 300 } } } },
        { level: 1, format: LevelFormat.BULLET, text: "–", alignment: AlignmentType.LEFT,
          style: { paragraph: { indent: { left: 1080, hanging: 300 } } } },
      ] },
      ...L.numberingConfigs,
    ],
  },
  sections: [
    {
      properties: { page: { size: { width: 12240, height: 15840 }, margin: { top: 1440, right: 1440, bottom: 1440, left: 1440 } } },
      children: [...cover],
    },
    {
      properties: { page: { size: { width: 12240, height: 15840 }, margin: { top: 1440, right: 1440, bottom: 1300, left: 1440 },
        pageNumbers: { start: 1 } } },
      headers: { default: new Header({ children: [new Paragraph({
        children: [new TextRun({ text: "Manual de software ROB3D · firmware v2.0", font: FONT, size: 17, color: "888888" })],
        alignment: AlignmentType.RIGHT, border: { bottom: { style: BorderStyle.SINGLE, size: 4, color: "DDDDDD", space: 4 } } })] }) },
      footers: { default: new Footer({ children: [new Paragraph({
        children: [new TextRun({ text: "Página ", font: FONT, size: 17, color: "888888" }),
          new TextRun({ children: [PageNumber.CURRENT], font: FONT, size: 17, color: "888888" }),
          new TextRun({ text: " de ", font: FONT, size: 17, color: "888888" }),
          new TextRun({ children: [PageNumber.TOTAL_PAGES], font: FONT, size: 17, color: "888888" })],
        alignment: AlignmentType.CENTER })] }) },
      children: [...toc, ...body],
    },
  ],
});

const out = path.join(__dirname, "Manual_Software_ROB3D.docx");
Packer.toBuffer(doc).then((buf) => {
  fs.writeFileSync(out, buf);
  const c = L.counters();
  console.log(`escrito ${out} (${(buf.length / 1024).toFixed(0)} KB, ${c.figCount} figuras, ${c.tabCount} tablas)`);
});
