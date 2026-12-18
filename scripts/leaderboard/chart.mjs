import { readFileSync } from 'node:fs'
import { chromium } from 'playwright-core'
import { escape } from './ranking.mjs'

const asset = (name) => readFileSync(new URL(import.meta.resolve(name)))
const ink = '#212c46',
  secondary = '#58667a',
  muted = '#758195'
const colors = ['#62dfb3', '#7dc5ff', '#ff997c', '#aaa2fb', '#ffcd62', '#fb93c1', '#8fa1ff']
const stroke = (w = 2.5) => `stroke="${ink}" stroke-linecap="round" stroke-linejoin="round" stroke-width="${w}"`
const txt = (x, y, t, size = 20, weight = 800, fill = ink, align = 'start', style = '') =>
  `<text x="${x}" y="${y}" font-size="${size}" font-weight="${weight}" fill="${fill}" text-anchor="${align}" style="${style}">${t}</text>`
const path = (d, fill, st = '') => `<path fill="${fill}" d="${d}" ${st}/>`
const rect = (x, y, w, h, r, c, st = '') =>
  `<rect x="${x}" y="${y}" width="${w}" height="${h}" rx="${r}" fill="${c}" ${st}/>`
const dot = (x, y, r, c, st = '') => `<circle cx="${x}" cy="${y}" r="${r}" fill="${c}" ${st}/>`
const group = (x, y, inner, s = 1, a = 0) =>
  `<g transform="translate(${x} ${y}) rotate(${a}) scale(${s})">${inner}</g>`
const star = (x, y, s, fill, sw = 0) =>
  group(
    x,
    y,
    path('M0 -10 Q1.4 -1.4 8 0 Q1.4 1.4 0 10 Q-1.4 1.4 -8 0 Q-1.4 -1.4 0 -10Z', fill, sw ? stroke(sw) : ''),
    s,
  )

// Camera in the header and crown above the highest-scoring entry.
const gold = '#ffcd48'
const camera =
  rect(-12, -22, 23, 14, 4, '#65d6bc', stroke(2.6)) +
  rect(-21, -18, 6, 5, 2, '#fc9578', stroke(2.4)) +
  rect(-25, -14, 50, 34, 8, '#7be5c8', stroke(2.8)) +
  path('M-23 -1H23V7H-23Z', '#4ab9a9') +
  dot(0, 3, 13.5, '#fffdf8', stroke(2.3)) +
  dot(0, 3, 9.6, ink) +
  dot(15, -7.5, 2.6, '#ffde67', stroke(1.5)) +
  dot(-3.5, 1, 1.5, 'white') +
  dot(3.5, 1, 1.5, 'white') +
  path('M-3 6 Q0 9 3 6', 'none', 'stroke="white" stroke-width="1.6" stroke-linecap="round"')
const crown =
  path('M-17 6 L-21 -12 L-8 -5 L0 -18 L8 -5 L21 -12 L17 6Z', gold, stroke(2.5)) +
  path('M-16 1 L16 1 L14.5 6H-14Z', '#f19d32') +
  rect(-18, 3, 36, 6, 3, '#ffe172', stroke(2.3)) +
  dot(-21, -12, 3.1, '#fff39a', stroke(2.2)) +
  dot(0, -18, 3.4, '#ffeb70', stroke(2.2)) +
  dot(21, -12, 3.1, '#ffeb70', stroke(2.2)) +
  path('M0 -9 L4 -4 L0 0 L-4 -4Z', '#ff8276', stroke(1.7))

const label = (row, x, y, mobile) =>
  txt(
    x,
    y,
    escape(row.model) +
      (row.effort
        ? `<tspan fill="${muted}" font-size="${mobile ? 17 : 20}" font-weight="700"> (${escape(row.effort)})</tspan>`
        : ''),
    mobile ? 21 : 23,
    900,
    ink,
    'start',
    'letter-spacing:-.35px',
  ) + txt(x, y + (mobile ? 21 : 25), '+ ' + escape(row.harness), mobile ? 16.5 : 18.5, 800, secondary)

function emblem(row, x, y, top, mobile) {
  const icon = row.icon
    ? asset('@lobehub/icons-static-svg/icons/' + row.icon + '.svg')
        .toString()
        .replace('<svg ', '<svg x="-18" y="-18" ')
        .replaceAll('="1em"', '="36"')
    : txt(0, 8, escape(Array.from(row.model)[0].toUpperCase()), 24, 900, ink, 'middle')
  return group(
    x,
    y,
    dot(0, 2, 28, ink) +
      dot(0, 0, 28, 'white', stroke(2.3)) +
      icon +
      (top
        ? group(-13, -26, crown, 0.91, -17) + star(24, -24, 0.66, gold, 2.7) + star(35, -14, 0.4, gold, 2.7)
        : ''),
    mobile ? 0.82 : 1,
  )
}

function bar(x, y, w, h, value, i) {
  const r = h / 2,
    b = (w * value) / 100,
    base = y - r
  let body =
    rect(x, base + 2, w, h, r, '#dcdace') +
    rect(x, base, w, h, r, '#f0f0eb', 'stroke="#d8dcd8" stroke-width="1.7"')
  if (value > 0) {
    body += rect(x, base + 2, b, h, r, ink) + rect(x, base, b, h, r, colors[i % colors.length], stroke(2.4))
    if (b > 24)
      body += path(
        `M${x + 10} ${base + 7} H${x + b - 10}`,
        'none',
        'stroke="#fff" stroke-opacity=".62" stroke-width="4" stroke-linecap="round"',
      )
    if (i < 3 && b > 55) body += star(x + b - 27, y, 1, 'white') + star(x + b - 42, y + 4, 0.48, '#ffffff')
  }
  return body
}

function draw(rows, sceneCount, mobile) {
  const w = mobile ? 510 : 1120
  const x = mobile ? 31 : 410,
    end = mobile ? w - 31 : w - 146,
    y = mobile ? 131 : 149,
    step = mobile ? 113 : 82
  const h = (mobile ? 118 : 130) + rows.length * step
  let art = rect(4, 7, w - 8, h - 9, 28, ink) + rect(4, 3, w - 8, h - 10, 28, '#fffcf4', stroke(3))
  art += group(mobile ? 50 : 59, mobile ? 47 : 51, camera, mobile ? 0.78 : 0.93, -9)
  art += txt(
    mobile ? 82 : 105,
    mobile ? 56 : 63,
    mobile ? 'APS' : 'As Pictured Score',
    mobile ? 30 : 36,
    900,
    ink,
    'start',
    'letter-spacing:-1px',
  )
  if (!mobile) art += txt(413, 63, '(APS)', 26, 900, secondary)
  art += txt(
    w - (mobile ? 31 : 41),
    mobile ? 53 : 59,
    `OrganizeIt  ·  ${sceneCount} scene${sceneCount === 1 ? '' : 's'}`,
    mobile ? 19 : 22,
    800,
    secondary,
    'end',
  )
  art += path(
    `M${mobile ? 29 : 37} ${mobile ? 82 : 94} H${w - (mobile ? 29 : 37)}`,
    'none',
    'stroke="#c5c5bb" stroke-dasharray="5 8" stroke-linecap="round" stroke-width="2"',
  )
  for (let i = 0; i < 5; i++) {
    const pos = x + ((end - x) * i) / 4
    if (!mobile)
      art += path(`M${pos} 119V${h - 41}`, 'none', 'stroke="#cbd0ce" stroke-width="1.7" stroke-dasharray="4 6"')
    art += txt(pos, h - (mobile ? 21 : 20), i * 25, mobile ? 14 : 16, 800, secondary, 'middle')
  }
  rows.forEach((row, i) => {
    const y0 = y + step * i
    art += emblem(row, mobile ? 56 : 64, y0, i === 0, mobile)
    art += `<g class="entry">${label(row, mobile ? 94 : 112, y0 - 3, mobile)}</g>`
    art += bar(x, mobile ? y0 + 44 : y0, end - x, mobile ? 23 : 36, +row.score.toFixed(2), i)
    art += txt(
      w - (mobile ? 30 : 39),
      y0 + 10,
      row.score.toFixed(2),
      mobile ? 27 : 31,
      900,
      ink,
      'end',
      'font-variant-numeric:tabular-nums;letter-spacing:-.6px',
    )
  })
  return {
    w,
    h,
    svg: `<svg xmlns="http://www.w3.org/2000/svg" width="${w}" height="${h}" style="font-family:Nunito;color:${ink}">${art}</svg>`,
  }
}

const css = [700, 800, 900]
  .map((weight) => {
    const font = asset(`@fontsource/nunito/files/nunito-latin-${weight}-normal.woff2`)
    return `@font-face{font-family:Nunito;font-weight:${weight};src:url(data:font/woff2;base64,${font.toString('base64')}) format('woff2')}`
  })
  .join('')

export async function render(rows, sceneCount) {
  const browser = await chromium.launch({ args: ['--disable-gpu'] })
  const images = new Map()
  try {
    for (const mobile of [false, true]) {
      const { w, h, svg } = draw(rows, sceneCount, mobile)
      const page = await browser.newPage({
        viewport: { width: w, height: h },
        deviceScaleFactor: 2,
        offline: true,
      })
      await page.setContent(
        `<!doctype html><meta charset="utf-8"><style>${css}body{margin:0}svg{display:block}</style>${svg}`,
      )
      await page.evaluate(async () => {
        await document.fonts.ready
        for (const font of document.fonts) {
          if (font.status === 'error') throw new Error('Failed to load Nunito ' + font.weight)
        }
        for (const text of document.querySelectorAll('.entry text')) {
          const length = text.getComputedTextLength()
          if (length > 282) {
            text.setAttribute('textLength', '282')
            text.setAttribute('lengthAdjust', 'spacingAndGlyphs')
          }
        }
      })
      const name = mobile ? 'pilot-mobile.png' : 'pilot.png'
      images.set(name, await page.screenshot({ omitBackground: true }))
      await page.close()
    }
    return images
  } finally {
    await browser.close()
  }
}
