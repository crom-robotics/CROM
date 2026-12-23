// Copyright 2026 Intelligent Robotics Lab
// Licensed under the Apache License, Version 2.0.
// Sets the theme before the page paints; src/theme.ts keeps it afterwards (same key, same rule).
(function () {
  var choice = null;
  try { choice = localStorage.getItem('crom-manager-theme'); } catch (e) { /* storage off */ }
  var dark = choice === 'dark' || (choice !== 'light' && window.matchMedia('(prefers-color-scheme: dark)').matches);
  document.documentElement.dataset.theme = dark ? 'dark' : 'light';
})();
