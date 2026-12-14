const {themes} = require('prism-react-renderer');
module.exports = {
  title: 'RoboLab Handbook',
  tagline: 'Run, inspect and extend the robotics stack',
  url: process.env.ROBOLAB_ORIGIN || 'http://localhost:3000',
  baseUrl: '/robolab/docs/',
  trailingSlash: true,
  favicon: 'img/mark.svg',
  onBrokenLinks: 'throw',
  markdown: {format: 'detect', hooks: {onBrokenMarkdownLinks: 'throw'}},
  presets: [['classic', {
    docs: {path: '../handbook', routeBasePath: '/', sidebarPath: './sidebars.js'},
    blog: false, pages: false, sitemap: false,
    theme: {customCss: './src/css/lab.css'},
  }]],
  themes: [['@easyops-cn/docusaurus-search-local', {
    hashed: false, docsDir: '../handbook', docsRouteBasePath: '/', indexBlog: false,
    searchBarShortcutHint: true, highlightSearchTermsOnTargetPage: true,
  }]],
  themeConfig: {
    navbar: {
      title: 'RoboLab Handbook', logo: {alt: '', src: 'img/mark.svg'},
      items: [
        {to: '/quickstart/', label: 'Quickstart', position: 'left'},
        {to: '/architecture/', label: 'Architecture', position: 'left'},
        {to: '/api/', label: 'API', position: 'left'},
        {href: 'https://github.com/johnhenning/robotics-lab', label: 'Source', position: 'right'},
        ...(process.env.ROBOLAB_ORIGIN ? [{href: process.env.ROBOLAB_ORIGIN + '/robolab', label: 'Open Studio', position: 'right'}] : []),
      ],
    },
    colorMode: {respectPrefersColorScheme: true},
    prism: {theme: themes.github, darkTheme: themes.dracula, additionalLanguages: ['bash','python','rust','cpp']},
  },
};
