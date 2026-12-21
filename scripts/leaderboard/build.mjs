import { readFileSync, writeFileSync } from 'node:fs'
import { rank, updateReadme } from './ranking.mjs'
import { render } from './chart.mjs'

const root = new URL('../../', import.meta.url)
const read = (path) => readFileSync(new URL(path, root), 'utf8')
const tasks = read('splits/organizeit_candidate8.txt').trim().split(/\s+/)
const rows = rank(read('docs/organizeit-8.csv'), tasks)
const readme = updateReadme(read('README.md'), rows)

// Finish validation and both renders before touching any published file.
const images = await render(rows, tasks.length)
for (const [name, png] of images) writeFileSync(new URL('docs/media/' + name, root), png)
writeFileSync(new URL('README.md', root), readme)
console.log(`Updated the README and both charts for ${rows.length} entries across ${tasks.length} scenes.`)
