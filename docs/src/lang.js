// English by default, French with ?lang=fr. The French text sits next to the English one, in data-fr.
export const french = new URLSearchParams(location.search).get('lang') === 'fr';
export const say = (english, translation) => (french ? translation : english);
export const number = (value, digits = 0) => value.toLocaleString(french ? 'fr-FR' : 'en-US', { minimumFractionDigits: digits, maximumFractionDigits: digits, useGrouping: false });

export function translate() {
  if (!french) return;
  document.documentElement.lang = 'fr';
  for (const node of document.querySelectorAll('[data-fr]')) {
    if (node.tagName === 'META') node.content = node.dataset.fr; else node.innerHTML = node.dataset.fr;
  }
  for (const node of document.querySelectorAll('[data-fr-label]')) node.setAttribute('aria-label', node.dataset.frLabel);
  for (const link of document.querySelectorAll('a[data-keep]')) {
    const url = new URL(link.getAttribute('href'), location.href);
    url.searchParams.set('lang', 'fr');
    link.href = url.href;
  }
  for (const link of document.querySelectorAll('a.lang')) {
    link.textContent = 'EN';
    link.setAttribute('aria-label', 'English');
    link.lang = 'en';
    link.href = location.pathname;
  }
}
