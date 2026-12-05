const menu = document.querySelector(".menu-toggle");
const navigation = document.getElementById("project-nav");
const mobile = window.matchMedia("(max-width: 48rem)");

function setOpen(open) {
  menu.setAttribute("aria-expanded", String(open));
  navigation.hidden = mobile.matches && !open;
}

function adaptMenu() {
  menu.hidden = !mobile.matches;
  setOpen(false);
}

menu.addEventListener("click", () => setOpen(navigation.hidden));
navigation.addEventListener("click", (event) => {
  if (mobile.matches && event.target.closest("a")) setOpen(false);
});
document.addEventListener("keydown", (event) => {
  if (event.key === "Escape" && mobile.matches && !navigation.hidden) {
    setOpen(false);
    menu.focus();
  }
});
mobile.addEventListener("change", adaptMenu);
adaptMenu();

function revealFragment() {
  const target = document.querySelector(":target");
  let section = target?.closest("details.subsection");
  if (!section) return;
  while (section) {
    section.open = true;
    section = section.parentElement.closest("details.subsection");
  }
  const summary = target.closest("summary");
  summary?.focus({ preventScroll: true });
  (summary || target).scrollIntoView({ block: "start" });
}

window.addEventListener("hashchange", revealFragment);
// Following the current fragment again after closing it does not fire hashchange.
document.addEventListener("click", (event) => {
  if (event.ctrlKey || event.metaKey || event.shiftKey || event.altKey) return;
  const link = event.target.closest("a[href]");
  if (link?.hash && link.href === location.href) revealFragment();
});
revealFragment();
