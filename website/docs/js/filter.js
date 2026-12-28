// The filter of the page "Find a feature". Without JavaScript the whole list shows and the filter stays hidden.
const box = document.querySelector("[data-filter]")
if (box) {
  const items = [...document.getElementById(box.dataset.filter).children].map(li => ({ li, text: li.textContent.toLowerCase() }))
  const count = box.querySelector(".count")
  const field = name => box.querySelector(`[name=${name}]`)
  const names = ["text", "car", "group", "state"]
  const start = new URLSearchParams(location.search)
  names.forEach(n => { if (start.has(n)) field(n).value = start.get(n) })

  const apply = () => {
    const words = field("text").value.toLowerCase().split(/\s+/).filter(Boolean)
    const [car, group, state] = ["car", "group", "state"].map(n => field(n).value)
    let shown = 0
    for (const { li, text } of items) {
      const ok = words.every(w => text.includes(w)) && (!car || [car, "both"].includes(li.dataset.car)) &&
        (!group || li.dataset.group === group) && (!state || li.dataset.state === state)
      li.hidden = !ok
      shown += ok
    }
    count.textContent = shown ? `${shown} of ${items.length} entries` : "No entry fits. Try fewer words, or All in the lists."
  }
  box.addEventListener("input", apply)
  box.hidden = false
  apply()
}
