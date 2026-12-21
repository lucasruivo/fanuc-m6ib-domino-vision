function val = get_field_or_default(s, fieldNames, defaultVal)
% GET_FIELD_OR_DEFAULT Returns the first non-empty field of struct S found in FIELDNAMES.
%   Several names are accepted so that legacy .mat files (Portuguese field names)
%   keep working. Falls back to DEFAULTVAL when none exists.
    for k = 1:numel(fieldNames)
        name = fieldNames{k};
        if isfield(s, name) && ~isempty(s.(name))
            val = double(s.(name));
            return;
        end
    end
    val = defaultVal;
end
