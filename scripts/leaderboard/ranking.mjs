import { parse } from 'csv-parse/sync'

// CSV model ID -> display name and Lobe Icons filename stem.
const models = new Map([
  ['gpt-6.3-astra', ['GPT-6.3 Astra', 'openai']],
  ['gpt-6.2-sol', ['GPT-6.2 Sol', 'openai']],
  ['claude-opus-5-6', ['Claude Opus 5.6', 'claude-color']],
  ['claude-sonnet-5-6', ['Claude Sonnet 5.6', 'claude-color']],
  ['gemini-helium-high', ['Gemini Helium', 'gemini-color']],
  ['gemini-4-neon-high', ['Gemini 4 Neon', 'gemini-color']],
  ['gemini-4-hydrogen-high', ['Gemini 4 Hydrogen', 'gemini-color']],
  ['claude-fable-5-2', ['Claude Fable 5.2', 'claude-color']],
  ['claude-opus-5-5', ['Claude Opus 5.5', 'claude-color']],
  ['deepseek-flash', ['DeepSeek V4.1 Flash', 'deepseek-color']],
  ['Qwen3.8-Flash-Next-Q8_0', ['Qwen3.8-Flash-Next', 'qwen-color']],
])

export function rank(csv, tasks) {
  const groups = new Map()
  const records = parse(csv, { columns: true, trim: true, skip_empty_lines: true, bom: true })
  if (!records.length || !tasks.length || new Set(tasks).size !== tasks.length) {
    throw new Error('Expected results and a nonempty split of unique tasks')
  }
  for (const row of records) {
    const { model, harness, effort, task } = row
    if (!model || !harness || effort == null || !tasks.includes(task)) {
      throw new Error(`Invalid model, harness, effort or task for ${model} / ${harness} / ${task}`)
    }
    const key = JSON.stringify([model, harness, effort])
    if (!groups.has(key)) groups.set(key, new Map())
    const scenes = groups.get(key)
    if (scenes.has(task)) throw new Error(`Duplicate ${task} for ${key}`)
    for (const field of [
      'aps',
      'final_match',
      'efficiency_score',
      'placed',
      'objects',
      'elapsed_s',
      'position_mm',
      'rotation_deg',
      'input_tokens',
      'output_tokens',
    ]) {
      if (field.endsWith('_tokens') && row[field] === '') {
        row[field] = null
        continue
      }
      const value = Number(row[field])
      if (
        !row[field] ||
        !Number.isFinite(value) ||
        value < 0 ||
        (['placed', 'objects', 'input_tokens', 'output_tokens'].includes(field) && !Number.isSafeInteger(value))
      ) {
        throw new Error(`Invalid ${field} for ${key} / ${task}`)
      }
      row[field] = value
    }
    if (Math.max(row.aps, row.final_match, row.efficiency_score) > 100 || !row.objects || row.placed > row.objects || row.rotation_deg > 180) {
      throw new Error(`Out-of-range score or pose metrics for ${key} / ${task}`)
    }
    if (Math.abs(row.aps - (row.final_match + row.efficiency_score) / 2) > 1e-8) {
      throw new Error(`Inconsistent APS for ${key} / ${task}`)
    }
    scenes.set(task, row)
  }

  const entries = []
  for (const [key, scenes] of groups) {
    const [id, harness, effort] = JSON.parse(key)
    const [model, icon] = models.get(id) ?? [id, null]
    const rows = tasks.map((task) => {
      if (!scenes.has(task)) throw new Error(`Missing ${task} for ${key}`)
      return scenes.get(task)
    })
    const sum = (fn) => rows.reduce((n, r) => n + fn(r), 0)
    const avg = (fn) => sum(fn) / rows.length
    const tokens = (field) => (rows.some((r) => r[field] !== null) ? sum((r) => r[field] ?? 0) : null)
    entries.push({
      model,
      icon,
      harness,
      effort,
      score: avg((r) => r.aps),
      finalMatch: avg((r) => r.final_match),
      efficiencyScore: avg((r) => r.efficiency_score),
      progress: 100 * avg((r) => r.placed / r.objects),
      position: avg((r) => r.position_mm),
      rotation: avg((r) => r.rotation_deg),
      seconds: Math.round(sum((r) => r.elapsed_s)),
      input: tokens('input_tokens'),
      output: tokens('output_tokens'),
      estimated: rows.some((r) => r.output_estimated === '1'),
    })
  }
  return entries.sort((a, b) => b.score - a.score)
}

export function escape(text) {
  return text.replaceAll('&', '&amp;').replaceAll('<', '&lt;').replaceAll('>', '&gt;').replaceAll('"', '&quot;')
}

const start = '<!-- leaderboard:start -->'
const end = '<!-- leaderboard:end -->'
const cell = (text) => escape(text).replaceAll('|', '&#124;').replaceAll('\n', ' ')
const count = (value) => (value === null ? '—' : value.toLocaleString('en-US'))
const pad = (n) => String(n).padStart(2, '0')
export const duration = (seconds) =>
  [Math.floor(seconds / 3600), pad(Math.floor(seconds / 60) % 60), pad(seconds % 60)].join(':')

export function updateReadme(readme, rows) {
  const before = readme.split(start)
  const after = readme.split(end)
  if (before.length !== 2 || after.length !== 2 || !before[1].includes(end)) {
    throw new Error('Expected one marked leaderboard section in README.md')
  }
  const table = [
    '| Model + Harness | APS | Final<br>Match | Efficiency<br>Score | Task<br>Progress | Total<br>Time | Position<br>Error | Rotation<br>Error | Input<br>Tokens | Output<br>Tokens |',
    '|:---|---:|---:|---:|---:|---:|---:|---:|---:|---:|',
  ]
  for (const r of rows) {
    const effort = r.effort ? `&nbsp;<sub>(${cell(r.effort)})</sub>` : ''
    const label = `**${cell(r.model).replaceAll(' ', '&nbsp;')}**${effort}<br><sub>+ ${cell(r.harness)}</sub>`
    const cells = [
      label,
      `**${r.score.toFixed(2)}**`,
      r.finalMatch.toFixed(2),
      r.efficiencyScore.toFixed(2),
      r.progress.toFixed(2) + '%',
      duration(r.seconds),
      r.position.toFixed(2) + '&nbsp;mm',
      r.rotation.toFixed(2) + '°',
      count(r.input),
      count(r.output) + (r.estimated ? '†' : ''),
    ]
    table.push('| ' + cells.join(' | ') + ' |')
  }
  return before[0] + start + '\n\n' + table.join('\n') + '\n\n' + end + after[1]
}
