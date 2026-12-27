"""Reads typed or spoken orders, like "two coffee cans and a tea box"."""
import re

ALL = 0  # as a count: every one on the table

SPOKEN = {
    'coffee_can': 'coffee can',
    'coffee_jar': 'coffee jar',
    'chocolate_powder': 'chocolate powder',
    'tea_box': 'tea box',
}

# The first group is there if there is more than one
PRODUCTS = [
    ('coffee_can', r'coffee (?:can|tin)(s)?|(?:can|tin)(s)? of coffee'),
    ('coffee_jar', r'coffee jar(s)?|jar(s)? of coffee'),
    ('chocolate_powder', r'(?:chocolate|cocoa) powder(s)?|chocolate(s)?|cocoa|nesquik(s)?'),
    ('tea_box', r'tea box(es)?|box(es)? of tea|tea(s)?'),
    ('coffee_jar', r'jar(s)?'),
    ('coffee_can', r'can(s)|tin(s)?'),
]

NUMBERS = {word: number for number, words in enumerate([
    'a an one another single', 'two couple pair', 'three', 'four', 'five', 'six', 'seven',
    'eight', 'nine', 'ten', 'eleven', 'twelve dozen'], start=1) for word in words.split()}

EVERYTHING = {'sort', 'clean', 'everything'}
FILLER = set("""
    and plus also then with of the my me us i we you it up please thanks thank now ok okay hi hello
    hey robot pack pick grab get give bring take put fetch place find need want would like could
    can will order have more for to in into box table from on off out let's lets id i'd
""".split())


def spoken(product, count):
    """Return for example "2 coffee cans"."""
    name = SPOKEN.get(product, product)
    if count == 1:
        return f'1 {name}'
    plural = name + ('es' if name.endswith('x') else 's')
    return f'all {plural}' if count == ALL else f'{count} {plural}'


def parse_order(text):
    """
    Return ([(product, count), ...], None), or (None, why the order isn't clear).

    An order for everything on the table is [('', ALL)]. Nothing is guessed: a word that
    isn't known makes the whole order unclear, so the box never gets something else.
    """
    text = re.sub(r"[^a-z0-9' ]+", ' and ', text.lower().replace('-', ' '))
    text = re.sub(r'\s+', ' ', text)
    text = re.sub(r'\b(?:in|into|to) (?:a|an|the|my|one) (?:order |cardboard )?box\b', ' ', text)
    # "a can" is a product, but "can you" is not
    counts = '|'.join([*NUMBERS, r'\d+', 'the', 'all', 'of'])
    text = re.sub(rf'\b({counts}) can\b(?! (?:i|we|you)\b)', r'\1 coffee can', text)
    for product, pattern in PRODUCTS:
        text = re.sub(
            rf'(?<![\w<])(?:{pattern})(?![\w>])',
            lambda m, name=product: f'<{name}{"+" if any(m.groups()) else ""}>', text)

    order = {}
    count = None
    the = everything = False
    for word in text.split():
        if word.startswith('<'):
            product, many = word.strip('<+>'), '+' in word
            if count is None:
                if many and not the:
                    return None, f'How many {spoken(product, 2)[2:]}?'
                count = ALL if many else 1
            if ALL in (count, order.get(product)):
                order[product] = ALL
            else:
                order[product] = order.get(product, 0) + count
            count, the = None, False
        elif word in NUMBERS or word.isdigit() and int(word) > 0:
            number = NUMBERS.get(word) or int(word)
            if count not in (None, 1):
                return None, f'Is it {count} or {number}?'
            count = number
        elif word == 'all':
            count = ALL
        elif word in EVERYTHING:
            everything = True
        elif word == 'coffee':
            return None, 'Coffee cans or coffee jars?'
        elif word not in FILLER:
            return None, f'I don\'t understand "{word}".'
        the = the and word == 'my' or word == 'the'

    if count == ALL and not order:
        everything, count = True, None
    if count is not None:
        return None, f'{count or "All"} of what?'
    if order:
        return list(order.items()), None
    if everything:
        return [('', ALL)], None
    return None, 'No product found in the order.'
