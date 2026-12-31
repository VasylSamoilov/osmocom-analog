"""Invented names, texts and figures of the demo pages (clips_pages.py)"""

# topic -> (headline, story)
STORIES = {
    'general': (
        ('Bridge at Riverton reopens a week early', 'Cars and bicycles use the old bridge again since this '
         'morning. The new railings follow in spring.'),
        ('Northport counts its trees', 'Volunteers listed 8,400 street trees in one weekend. The map will be '
         'open to everyone.'),
        ('Night ferry runs until Sunday', 'The extra crossings to Bayview stay for the harbour festival. The '
         'last boat leaves at one.')),
    'world': (
        ('Island states agree on weather buoys', 'Twelve buoys will report wind and waves every hour. The '
         'first goes into the water in June.'),
        ('Mountain railway links two valleys', 'The tunnel took nine years to build. Trains need eleven '
         'minutes from end to end.'),
        ('Seed bank opens its second vault', 'It holds samples of 3,000 kinds of grain. Farmers may ask for '
         'small amounts.')),
    'politics': (
        ('Council votes for longer library hours', 'The change starts next month. Two members asked for a '
         'trial period first.'),
        ('Lakeside plans a vote on the new park', 'Three drafts are on show in the town hall. The vote is in '
         'autumn.'),
        ('Committee wants simpler forms', 'The building permit shall fit on one page. A first version is '
         'being tested.')),
    'business': (
        ('Sample 100 closes slightly higher', 'Makers of kettles and bicycles gained most. Trading was quiet '
         'before the holiday.'),
        ('Demo Systems opens a second plant', 'The company will hire 120 people in Hillcrest. Production '
         'starts in March.'),
        ('Example Foods cuts its forecast', 'A late harvest made fruit dear. The company still expects a '
         'profit.')),
    'tech': (
        ('Small radios last a month on one battery', 'The new receiver sleeps between calls. It listens for '
         'less than one second a minute.'),
        ('Students build a weather balloon', 'It rose to 31 kilometres and sent pictures all the way. A '
         'farmer found the box.'),
        ('Old computers get a museum', 'Most of the machines still run. Visitors may type on ten of them.')),
    'science': (
        ('Otters return to the Mill River', 'Researchers saw a family of five. The water is cleaner than ten '
         'years ago.'),
        ('A comet for patient eyes', 'It stands low in the west after sunset. Binoculars help.'),
        ('How bees find their way home', 'A study followed 200 bees with tiny tags. Landmarks matter more '
         'than the sun.')),
    'living': (
        ('Ten soups for cold evenings', 'All need less than half an hour. The bean soup won the test.'),
        ('Walking groups meet on Saturdays', 'The routes are flat and about five kilometres long. Dogs are '
         'welcome.'),
        ('Sleep better with a fixed hour', 'Doctors advise the same bedtime every day. Screens should stay '
         'in another room.')),
    'travel': (
        ('Slow trains along the coast', 'The trip takes four hours and has the best views on the left. Seats '
         'can be reserved.'),
        ('Five towns for a rainy weekend', 'Each has a covered market and a museum. Bayview has both in one '
         'house.'),
        ('Pack less, carry better', 'Lay everything out, then leave a third at home. Shoes weigh most.')),
    'entertainment': (
        ('Harbour film wins at the festival', '"The Last Ferry" was made with a crew of six. It opens in '
         'theatres on Friday.'),
        ('Choir sings in the empty silo', 'The echo lasts nine seconds. Both concerts are sold out.'),
        ('Radio play returns after 20 years', 'The old cast speaks again. The first part is on Sunday at '
         'eight.')),
    'sport': (
        ('Herons win in the last minute', 'Northport turned the game with two late goals. Coach and fans '
         'stayed until midnight.'),
        ('Record field at the Hillcrest run', 'More than 3,000 people start on Sunday. The course follows '
         'the river.'),
        ('Otters sign a young keeper', 'The new player is 19 and comes from the Riverton school team. The '
         'season starts in two weeks.')),
    'weather': (
        ('Mild days, cool nights', 'The high stays over the coast until Friday. Fog forms along the rivers.'),
        ('First snow above 1,200 metres', 'The pass road stays open. Winter tyres are advised.'),
        ('Storm season was a quiet one', 'Only two named storms reached the coast. The harbour lost no '
         'working day.'))}
# words in an address or a chosen category -> topic; the first that fits
TOPIC_WORDS = (
    (r'weather', 'weather'), (r'politic', 'politics'), (r'world', 'world'),
    (r'tech|internet', 'tech'), (r'science', 'science'),
    (r'business|market|financ|money|/md\.|rthead|topnews|stock|bond|earning|econom', 'business'),
    (r'living|health|food|/ld\.', 'living'), (r'travel|transport', 'travel'),
    (r'entertain|media|leisure', 'entertainment'), (r'espn|sport|/sd\.', 'sport'))
INDICES = ('Sample 100', 'Demo Composite', 'Test 500', 'Mock Small Cap')
PLAYERS = ('A. Heron', 'B. Marsh', 'C. Fields', 'D. Rivers', 'E. Woods', 'F. Stone')
OPPONENTS = ('Herons', 'Otters', 'Owls', 'Foxes', 'Gulls', 'Elks')
STREETS = ('Harbour St', 'Mill Rd', 'Park Ave', 'Hill Rd', 'Station Sq', 'Ferry Ln')
TURNS = ('Left on', 'Right on', 'Straight on', 'Left on')
INCIDENTS = ('roadworks, one lane closed', 'slow traffic', 'accident, cleared', 'traffic flows freely',
             'closed for a parade until 18:00')
# kind of business -> names
BUSINESSES = {
    'hotel': ('Harbour View Inn', 'Hotel Example', 'Mill House', 'Sample Suites'),
    'food': ('The Copper Kettle', 'Noodle Corner', 'Demo Diner', 'Pasta Sample'),
    'taxi': ('Blue Cab Demo', 'Example Taxi', 'City Ride Sample'),
    'rental': ('Sample Car Hire', 'Demo Wheels', 'Example Motors'),
    'tow': ('Demo Towing', 'Sample Road Help', 'Example Recovery'),
    'books': ('Bookshop on the Quay', 'Sample Pages', 'The Paper Lantern'),
    'theatre': ('Roxy Sample', 'Harbour Lights', 'Studio Demo', 'Grand Example'),
    'shop': ('Sample & Sons', 'Demo Trading', 'The Example Shop', 'Corner House')}
FILMS = (('The Last Ferry', 'Drama'), ('Kettle Island', 'Comedy'), ('Nine Lighthouses', 'Family'),
         ('Signal at Midnight', 'Thriller'), ('Owls of Hillcrest', 'Documentary'))
# kind of goods -> (title, maker)
PRODUCTS = {
    'books': (('Tides and Timetables', 'A. Heron'), ('The Quiet Harbour', 'B. Marsh'),
              ('Maps for Beginners', 'C. Fields'), ('A Short Course in Soup', 'E. Woods')),
    'music': (('Evening Crossing', 'The Buoys'), ('Slow Train', 'Mill Road Trio'),
              ('Songs from the Silo', 'Hillcrest Choir'), ('Night Signals', 'D. Rivers')),
    'video': (('The Last Ferry', 'DVD'), ('Kettle Island', 'Video'), ('Nine Lighthouses', 'DVD')),
    'goods': (('Steel kettle, 1.5 litres', 'Sample Industries'), ('Pocket torch', 'Demo Systems'),
              ('Folding map case', 'Example Goods'), ('Wooden puzzle', 'Mockup Toys'))}
PRODUCT_WORDS = ((r'music|classical|ms\.pl', 'music'), (r'video', 'video'), (r'book|bs\.pl', 'books'))
AIRPORTS = (('NPT', 'Northport'), ('LKS', 'Lakeside'), ('HCR', 'Hillcrest'), ('RVT', 'Riverton'),
            ('BYV', 'Bayview'))
# directory of the i705's MyPalm: category -> (name, host of a demo application)
DIRECTORY = {
    'finance': (('Quotes and markets', 'fens.fidelityinv.com'), ('Market news', 'www2.marketwatch.com')),
    'travel': (('Flights and hotels', 'dps1.travelocity.com'), ('Routes and traffic', 'palm.mapquest.com'),
               ('Help on the road', 'secure.1800towtruck.com')),
    'news': (('News', 'www.abcnews.go.com'), ('Daily paper', 'www.usatoday.com'),
             ('Business paper', 'public.wsj.com')),
    'portals': (('Questions and answers', 'anywhere.ask.com'), ('Web search', 'www.google.com')),
    'sports': (('Scores and standings', 'espn.go.com'),),
    'entertainment': (('Films and theatres', 'www.moviefone.com'), ('Books and music', 'ws7.com')),
    'shopping': (('Shop', 'www.amazon.com'), ('Books and music', 'ws7.com'),
                 ('Shops near you', 'www.vicinity.com')),
    'local': (('Weather', 'harvest.weather.com'), ('Yellow pages', 'palm.uswestdex.com'),
              ('People', 'people.yahoo.com'))}
DOWNLOADS = ('Weather', 'Quotes', 'Scores', 'Flights', 'Maps', 'Reference')
