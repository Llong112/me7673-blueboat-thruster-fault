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
