const fs = require('node:fs');
const path = require('node:path');
const group = (label, items) => ({type:'category', label, items, collapsed:false});
const packages = fs.readdirSync(path.join(__dirname, '../handbook/api'))
  .filter(name => name.endsWith('.md') && name !== 'index.md')
  .sort().map(name => 'api/' + name.slice(0, -3));

module.exports = {handbook: [
  'index',
  group('User guides', ['quickstart', 'methods', 'studio', 'replay']),
  group('Develop the stack', ['architecture','planner','simulation','estimation','runtime','experiments']),
  'http',
  {type:'category', label:'Python API', link:{type:'doc',id:'api/index'}, items:packages},
  'contribute',
]};
