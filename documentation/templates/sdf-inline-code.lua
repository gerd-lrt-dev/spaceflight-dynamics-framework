-- SPDX-License-Identifier: MIT
-- Allow TeX line breaks at existing spaces in inline code, without editing its text.
function Code(el)
  if FORMAT ~= 'latex' or not el.text:find(' ') then return nil end
  local result = pandoc.List()
  local start = 1
  while start <= #el.text do
    local first, last = el.text:find(' +', start)
    if not first then
      result:insert(pandoc.Code(el.text:sub(start), el.attr))
      break
    end
    if first > start then result:insert(pandoc.Code(el.text:sub(start, first - 1), el.attr)) end
    for _ = first, last do result:insert(pandoc.Space()) end
    start = last + 1
  end
  return result
end
